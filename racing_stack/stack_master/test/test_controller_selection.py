"""Expand Jazzy launch actions offline. No process or ROS participant is started."""
import json
import os
from pathlib import Path
from unittest.mock import patch
from urllib.parse import urlparse
from xml.etree import ElementTree

import pytest
import yaml
from launch import LaunchContext
from launch.actions import ExecuteProcess, TimerAction
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import Command
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


@pytest.fixture
def expand(monkeypatch, tmp_path):
    root = Path(__file__).resolve().parents[1]
    calls = {}
    environments = {}
    params = {}
    allow_mpc = False

    def capture(node, context):
        assert isinstance(node, Node)
        name = node.node_name.removeprefix(Node.UNSPECIFIED_NODE_NAMESPACE)
        assert name not in calls
        environments[name] = context.environment.copy()
        calls[name] = params.pop(node.node_name, {})
        if name in ('/state_machine', '/static_avoidance_planner'):
            files = context.launch_configurations['global_params']
            for file in files:
                values = yaml.safe_load(Path(file).read_text())
                calls[name].update(values[name[1:]]['ros__parameters'])
        else:
            assert not context.launch_configurations.get('global_params')
        if name == '/ego_robot_state_publisher':
            target = dict(node.expanded_remapping_rules)['/robot_description']
            calls[name]['description_topic'] = '/' + target.lstrip('/')

    def collect(node, values):
        params.setdefault(node.node_name, {}).update(values)
        return __file__  # existing placeholder, never executed

    find = FindPackageShare.find

    def source_share(sub, package):
        if package == 'jsnd_mpc':
            assert allow_mpc, 'PP must not resolve jsnd_mpc'
            return str(root.parent / 'jsnd_mpc')
        if package == 'stack_master':
            return str(root)
        if package == 'f1tenth_gym_ros':
            return str(root.parent / 'race_utils/unicorn_gym/f1tenth_gym_ros')
        if package == 'virtual_perception':
            return str(root.parent / 'race_utils/unicorn_gym/virtual_perception')
        if package == 'vesc_ackermann':
            return str(root.parent / 'sensor/vesc/vesc_ackermann')
        return find(sub, package)

    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path))
    monkeypatch.setattr(FindPackageShare, 'find', source_share)
    monkeypatch.setattr(ExecuteProcess, 'execute', capture)
    monkeypatch.setattr(TimerAction, 'execute', lambda *_: None)
    monkeypatch.setattr(Command, 'perform', lambda *_: 'mock xacro')
    monkeypatch.setattr(Node, '_create_params_file_from_dict', collect)

    def run(launch_file='race.launch.xml', **args):
        nonlocal allow_mpc
        allow_mpc = args.get('controller') == 'mpc' or launch_file == 'gpr_training.launch.xml'
        context = LaunchContext()
        context.launch_configurations.update({'map': 'test0', 'virtual': 'false', **args})
        source = AnyLaunchDescriptionSource(str(root / 'launch' / launch_file))

        def visit(entity):
            for child in entity.visit(context) or []:
                visit(child)

        # LaunchContext.environment points to os.environ, even during offline expansion.
        with patch.dict(os.environ):
            visit(source.get_launch_description(context))
        return environments

    return run, calls


@pytest.mark.parametrize('sim', ['true', 'false'])
def test_stack_dds_at_every_node(expand, sim, monkeypatch):
    # Simulate an old SIM terminal or a stale IDE environment.
    monkeypatch.setenv('ROS_DOMAIN_ID', '197')
    monkeypatch.setenv('RMW_IMPLEMENTATION', 'rmw_fastrtps_cpp')
    monkeypatch.setenv('CYCLONEDDS_URI', 'file:///missing/cyclonedds.xml')
    monkeypatch.setenv('FASTRTPS_DEFAULT_PROFILES_FILE', '/missing/loopback.xml')
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setenv('ROS_STATIC_PEERS', '192.0.2.1')
    monkeypatch.delenv('OPENBLAS_NUM_THREADS', raising=False)
    run, _ = expand
    envs = run(sim=sim)
    assert {'/simple_mux', '/controller_manager', '/state_machine'} <= envs.keys()
    assert ('/bridge' in envs) is (sim == 'true')
    assert len({e['CYCLONEDDS_URI'] for e in envs.values()}) == 1
    for env in envs.values():
        assert env['ROS_DOMAIN_ID'] == '173'
        assert env['RMW_IMPLEMENTATION'] == 'rmw_cyclonedds_cpp'
        assert 'ROS_LOCALHOST_ONLY' not in env
        assert 'FASTRTPS_DEFAULT_PROFILES_FILE' not in env
    env = envs['/simple_mux']
    profile = ElementTree.parse(urlparse(env['CYCLONEDDS_URI']).path)
    interfaces = profile.findall('.//{*}NetworkInterface')
    if sim == 'true':
        assert env['ROS_AUTOMATIC_DISCOVERY_RANGE'] == 'SYSTEM_DEFAULT'
        assert 'ROS_STATIC_PEERS' not in env
        assert env['OPENBLAS_NUM_THREADS'] == '1'
        assert [i.get('address') for i in interfaces] == ['127.0.0.1']
        assert profile.findtext('.//{*}Tag') == 'jsnd_sim'
    else:
        assert env['ROS_AUTOMATIC_DISCOVERY_RANGE'] == 'SUBNET'
        assert 'OPENBLAS_NUM_THREADS' not in env
        assert any(i.get('name') for i in interfaces)
        assert profile.find('.//{*}Tag') is None


@pytest.mark.parametrize('sim', ['true', 'false'])
def test_pitwall_profile(expand, sim, monkeypatch):
    monkeypatch.setenv('CYCLONEDDS_URI', 'file:///operator/laptop.xml')
    run, _ = expand
    envs = run('pitwall.launch.xml', sim=sim)
    assert '/rviz2' in envs
    for env in envs.values():
        if sim == 'true':
            assert env['CYCLONEDDS_URI'].endswith('/SIM/cyclonedds.xml')
            assert env['ROS_DOMAIN_ID'] == '173'
        else:
            assert env['CYCLONEDDS_URI'] == 'file:///operator/laptop.xml'


@pytest.mark.parametrize('args,mpc', [
    ({}, False),
    ({'controller': 'pure_pursuit', 'gpr': 'on', 'gpr_model': '/tmp/unused.json'}, False),
    ({'controller': 'mpc'}, True),
    ({'controller': 'mpc', 'vehicle_profile': 'jsnd_car', 'calibration_file': '/tmp/car.yaml'}, True)
])
def test_sim_exclusive(expand, args, mpc):
    run, nodes = expand
    run(sim='true', **args)
    assert ('/mpc_controller' in nodes) is mpc
    assert ('/controller_manager' in nodes) is not mpc
    assert nodes['/bridge']['publish_mpc_state'] is mpc
    assert nodes['/simple_mux']['out_topic'] == '/vesc/ackermann_cmd'
    assert nodes['/simple_mux']['in_topic'] == '/vesc/high_level/ackermann_cmd'
    assert nodes['/static_avoidance_planner']['evasion_distance'] == (.42 if mpc else .35)
    assert nodes['/state_machine']['overtaking_ttl_sec'] == (1.8 if mpc else 1.)
    if mpc:
        waypoints = Path(nodes['/bridge']['map_path']).with_name('global_waypoints.json')
        first = json.loads(waypoints.read_text())['global_traj_wpnts_iqp']['wpnts'][0]
        assert [nodes['/bridge'][k] for k in ('sx', 'sy', 'stheta')] == pytest.approx(
            [first['x_m'], first['y_m'], first['psi_rad']])
        assert nodes['/mpc_controller'] == {
            'sim': True,
            'virtual': False,
            'vehicle_profile': args.get('vehicle_profile', 'sim'),
            'calibration_file': args.get('calibration_file', ''),
            'gpr_model': args.get('gpr_model', ''),
            'car_speed_response': False,
        }
    else:
        assert {'sx', 'sy', 'stheta'}.isdisjoint(nodes['/bridge'])
        assert nodes['/controller_manager']['sim'] is True
        assert 'gpr_model' not in nodes['/controller_manager']
        assert 'car_speed_response' not in nodes['/controller_manager']
        assert nodes['/controller_manager']['save_yaml_path'].endswith('/config/controller.yaml')


def test_mpc_keeps_other_map_spawn(expand):
    run, nodes = expand
    run(map='test1', sim='true', controller='mpc')
    assert {'sx', 'sy', 'stheta'}.isdisjoint(nodes['/bridge'])


@pytest.mark.parametrize('sim,platform', [('true', 'sim'), ('false', 'car')])
def test_gpr_on_selects_the_platform_default(expand, monkeypatch, tmp_path, sim, platform):
    monkeypatch.setenv('ROS_HOME', str(tmp_path))
    model = tmp_path / 'jsnd_mpc' / 'gpr' / f'{platform}.json'
    model.parent.mkdir(parents=True)
    model.touch()
    run, nodes = expand
    run(sim=sim, controller='mpc', gpr='on')
    assert nodes['/mpc_controller']['gpr_model'] == str(model)


@pytest.mark.parametrize('mode', ['auto', 'on', 'off'])
def test_gpr_with_explicit_model(expand, tmp_path, mode):
    model = tmp_path / 'model.json'
    model.touch()
    run, nodes = expand
    run(sim='true', controller='mpc', gpr=mode, gpr_model=str(model))
    assert nodes['/mpc_controller']['gpr_model'] == ('' if mode == 'off' else str(model))


def test_gpr_on_requires_a_model_before_starting_nodes(expand, monkeypatch, tmp_path):
    monkeypatch.setenv('ROS_HOME', str(tmp_path))
    run, nodes = expand
    with pytest.raises(RuntimeError, match='MPCC GPR model not found'):
        run(controller='mpc', gpr='on')
    assert not nodes


@pytest.mark.parametrize('sim', ['true', 'false'])
def test_gpr_training_launch_starts_baseline_mpc_and_recorder(expand, tmp_path, sim):
    run, nodes = expand
    run('gpr_training.launch.xml', sim=sim, output_dir=str(tmp_path), gpr='on')
    assert '/controller_manager' not in nodes
    assert nodes['/mpc_controller']['gpr_model'] == ''
    assert nodes['/mpc_controller']['car_speed_response'] is (sim == 'false')
    assert nodes['/mpc_gpr_session'] == dict(sim=sim == 'true', map='test0', output_dir=str(tmp_path))
    assert '/lap_analyser' in nodes


@pytest.mark.parametrize('virtual', [True, False])
def test_opponent_model_requires_virtual_tf_source(expand, virtual):
    run, nodes = expand
    run(sim='true', controller='mpc', virtual=str(virtual).lower())
    assert '/ego_robot_state_publisher' in nodes
    assert ('/opp_robot_state_publisher' in nodes) is virtual
    assert ('/opponent_vehicle' in nodes) is virtual
    assert nodes['/mpc_controller']['virtual'] is virtual
    if virtual:
        assert nodes['/opponent_vehicle']['sim'] is True


@pytest.mark.parametrize('controller', ['mpc', 'pure_pursuit'])
def test_real_controller_selection(expand, controller):
    run, nodes = expand
    run(controller=controller)
    mpc = controller == 'mpc'
    assert '/bridge' not in nodes
    assert '/particle_filter' in nodes
    assert nodes['/simple_mux']['hardware_mpcc'] is mpc
    assert nodes['/speed_sector_tuner']['phase_multiplier'] == 1.0
    assert Path(nodes['/simple_mux']['mpcc_vehicle_config']) == (
        Path(__file__).resolve().parents[1] / 'config/CAR/vehicle_config.yaml')
    assert ('/controller_manager' in nodes) is not mpc
    assert ('/mpc_controller' in nodes) is mpc
    if mpc:
        assert nodes['/mpc_controller'] == dict(
            sim=False, vehicle_profile='jsnd_car', virtual=False, calibration_file='', gpr_model='',
            car_speed_response=True)
    else:
        assert 'car_speed_response' not in nodes['/controller_manager']


def test_car_speed_response_can_be_disabled_in_real_mpc(expand):
    run, nodes = expand
    run(controller='mpc', car_speed_response='false')
    assert nodes['/mpc_controller']['car_speed_response'] is False


@pytest.mark.parametrize('args,expected', [({'sim': 'true'}, 1.0), ({'speed_scale': '1.25'}, 1.25)])
def test_race_mpc_speed_scale_default_and_override(expand, args, expected):
    run, nodes = expand
    run(controller='mpc', **args)
    assert nodes['/speed_sector_tuner']['phase_multiplier'] == expected


@pytest.mark.parametrize('args,reason', [
    ({'controller': 'mpc', 'virtual': 'true'}, 'virtual:=false'),
    ({'controller': 'mpc', 'localization': 'kiss'}, 'localization:=pf'),
    ({'controller': 'mpc', 'vehicle_profile': 'sim'}, 'vehicle_profile:=jsnd_car'),
    ({'controller': 'mpcc', 'sim': 'true'}, 'controller'),
    ({'controller': 'mpc', 'sim': 'true', 'vehicle_profile': 'typo'}, 'vehicle_profile'),
    ({'controller': 'mpc', 'sim': 'true', 'car_speed_response': 'true'}, 'requires real-car MPC'),
])
def test_reject_before_any_process(expand, args, reason):
    run, nodes = expand
    with pytest.raises(RuntimeError, match=reason):
        run(**args)
    assert not nodes


def test_late_pitwall_can_receive_ego_description(expand):
    run, nodes = expand
    run(sim='true')
    topic = nodes['/ego_robot_state_publisher']['description_topic']

    def ego_models(displays):
        for display in displays:
            if display['Enabled']:
                if (display['Class'].endswith('/RobotModel')
                        and 'base_link' in display['Links']):
                    yield display
                yield from ego_models(display.get('Displays', []))

    config = Path(__file__).resolve().parents[1] / 'config'
    for name in ('pitwall.rviz', 'pitwall_race.rviz'):
        manager = yaml.safe_load((config / name).read_text())['Visualization Manager']
        model, = ego_models(manager['Displays'])
        assert model['Visual Enabled'] and model['Links']['base_link']['Value']
        assert model['Description Topic']['Value'] == topic
        assert model['Description Topic']['Durability Policy'] == 'Transient Local'
        close_up, = (view for view in manager['Views']['Saved'] if view['Name'] == 'Ego close-up')
        assert close_up['Target Frame'] == 'base_link'


def test_sim_pitwall_shows_mpcc_prediction_by_default():
    config = Path(__file__).resolve().parents[1] / 'config' / 'pitwall.rviz'
    manager = yaml.safe_load(config.read_text())['Visualization Manager']
    assert manager['Global Options']['Fixed Frame'] == 'map'
    controls, = (d for d in manager['Displays'] if d['Name'] == 'CONTROL')
    prediction, = (d for d in controls['Displays'] if d['Name'] == 'MPCC prediction')
    assert controls['Enabled'] and prediction['Enabled']
    assert prediction['Class'] == 'rviz_default_plugins/MarkerArray'
    assert prediction['Topic']['Value'] == '/mpc/prediction_markers'
    views = manager['Views']
    # Negative orthographic scale turns camera-facing labels upside down.
    for camera in [views['Current'], *views['Saved']]:
        if camera['Class'] == 'rviz_default_plugins/TopDownOrtho':
            assert camera['Scale'] > 0, camera['Name']
    view, = (v for v in views['Saved'] if v['Name'] == 'MPCC horizon')
    assert view['Target Frame'] == 'base_link'
