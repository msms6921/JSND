"""Jazzy message contracts with fake publishers. No ROS initialization or DDS."""
from collections import deque
from concurrent.futures import Future
import json
from time import monotonic
from types import SimpleNamespace as Obj
from unittest.mock import Mock

import numpy as np
import pytest
from rclpy.time import Time
from rclpy.serialization import deserialize_message, serialize_message
from visualization_msgs.msg import Marker, MarkerArray

from jsnd_mpc.avoid_hold import AvoidHold
from jsnd_mpc.node import ControllerNode, footprint
from jsnd_mpc.safety import OBSTACLE_WAIT, Deadline
from jsnd_mpc.telemetry import DriveSummary
from jsnd_mpc.vehicle import load_vehicle
from jsnd_mpc.visualization import prediction_markers


def fake_node():
    node = object.__new__(ControllerNode)
    node.sim = True
    node.p = load_vehicle()
    node.c = {'odom_age': .1, 'strategy_age': .2, 'speed_max': 2., 'recovery_exit': .1}
    node.get_clock = lambda: Obj(now=lambda: Time(seconds=5))
    node.get_logger = Mock()
    node.last_reason = None
    node.recovering = False
    node.last_view = 0.
    node.drive, node.info, node.pred, node.plan = Mock(), Mock(), Mock(), Mock()
    node.markers = Mock()
    node.markers.get_subscription_count.return_value = 1
    node.pair = Obj(latest=None, clear=Mock())
    node.obstacles = {}
    node.summary = DriveSummary()
    node.mux = None
    node.length = None
    node.line = object()
    node.new_pose = False
    node.residuals = Mock()
    node.job = Deadline(.016)
    node.sent = deque()
    node.plans = deque(maxlen=3)
    node.pending_plan = None
    node.retry_reason = None
    node.strategy = None
    node.fallback = Mock(command=None)
    node.resume, node.served = None, False
    node.hold, node.held, node.waiting = AvoidHold(node.c, node.p.width), False, False
    node.clear_since = node.tracked = node.frenet = None
    return node


def test_speed_response_uses_only_confirmed_mpc_mux_commands():
    node = fake_node()
    node.pair.add_speed_command = Mock()
    drive = node.command(2., .125)
    node.sent.append((5_000_000_000, 2., .125, np.zeros(2)))
    node.mux_feedback(drive)
    node.pair.add_speed_command.assert_called_once_with(5_000_000_000, 2.)
    drive.drive.steering_angle = .25
    node.mux_feedback(drive)
    node.pair.add_speed_command.assert_called_with(5_000_000_000, 0.)


@pytest.mark.parametrize('reason', ['timeout','exception','stale','missing'])
def test_failures_publish_zero_not_cached_command(reason):
    node = fake_node()
    node.command(2., .2)
    if reason in ('timeout','exception'):
        node.job.valid = True
        node.job.future = Future()
        node.job.start = monotonic() - (1 if reason=='timeout' else 0)
        if reason=='exception':
            node.job.future.set_exception(RuntimeError('infeasible'))
        node.poll()
    else:
        if reason=='stale':
            node.pair.latest = (4_000_000_000, np.zeros(7))
        node.tick()
    msg = node.drive.publish.call_args.args[0]
    assert msg.drive.speed == msg.drive.steering_angle == 0
    assert node.need_reset
    info = json.loads(node.info.publish.call_args.args[0].data)
    assert info['status'] == 'stop' and info['reason']
    if reason=='timeout':
        node.job.future.set_result({'speed':2.})
        node.poll()
        assert node.drive.publish.call_count == 2


@pytest.mark.parametrize('guard', ['map', 'static', 'dynamic', 'reroute'])
def test_reentry_vetoes_stale_snapshot_before_publish(guard):
    node = fake_node()
    node.strategy = Obj(header=Obj(stamp=Time(seconds=5).to_msg(), frame_id='map'),
                        state='GB_TRACK')
    node.recovery_map = object()
    node.snapshot = (5_000_000_000, np.zeros(7), node.strategy, node.recovery_map, node.line)
    node.obstacles = {}
    node.control = Obj(times=np.array([.02]), body_length=.58, body_width=.2032,
                       target_max=node.c['speed_max'])
    if guard == 'map':
        node.recovery_map = object()
        reason = 'recovery map changed'
    elif guard == 'reroute':
        node.strategy = Obj(header=node.strategy.header, state='GB_TRACK')
        ref = np.zeros((2, 5))
        ref[:, 3] = .5
        ref[1, 1] = .3
        node.control.ref = Obj(build=Mock(return_value=ref), recovering=True,
                               spatial=np.column_stack([ref, [0., .1]]))
        reason = 'recovery path changed'
    else:
        node.obstacles[guard] = Obj(header=Obj(stamp=Time(seconds=4).to_msg(), frame_id='map'),
                                    obstacles=[])
        reason = f'stale {guard} recovery obstacles'
    node.job.future = Future()
    node.job.future.set_result(dict(recovering=True, progress=np.array([0.,.1]), states=np.zeros((2, 7)), speed=.5, steer=.024,
                                    reference=np.zeros((2, 5))))
    node.job.valid = True
    node.job.start = monotonic()
    node.poll()
    node.drive.publish.assert_called_once()
    drive = node.drive.publish.call_args.args[0].drive
    assert drive.speed == drive.steering_angle == 0.
    assert reason in node.last_reason


def test_initial_pose_clears_old_reentry_only_after_worker_exits():
    node = fake_node()
    node.control = Mock()
    node.job.future = Future()
    node.job.valid = True
    node.initial_pose(None)
    node.tick()
    node.control.reset.assert_not_called()
    node.job.future.set_result({})
    node.pair.latest = (5_000_000_000, np.zeros(7))
    node.strategy = Obj(header=Obj(stamp=Time(seconds=5).to_msg(), frame_id='map'),
                        state='GB_TRACK')
    node.pool, node.recovery_map = Mock(), object()
    node.tick()
    node.control.reset.assert_called_once_with(keep_recovery=False)
    node.pool.submit.assert_called_once()


@pytest.mark.parametrize('mode', ['GB_TRACK', 'OVERTAKE'])
def test_new_static_obstacle_vetoes_completed_solve(mode):
    node = fake_node()
    node.c.update(braking=2., margin=.05, static_reaction_s=.15, static_min_lookahead_m=1.5)
    header = Obj(stamp=Time(seconds=5).to_msg(), frame_id='map')
    node.strategy = Obj(header=header, state=mode)
    node.recovery_map = object()
    node.control = Obj(body_length=.58, times=np.array([.02, .05]))
    states = np.zeros((3, 7))
    states[:, 0] = [0., .5, 1.]
    node.snapshot = (5_000_000_000, states[0], node.strategy, node.recovery_map, node.line)
    node.job.future = Future()
    node.job.valid = True
    node.job.start = monotonic()
    node.job.future.set_result(dict(recovering=False, states=states, speed=2., steer=.04))
    obs = Obj(x_m=1.2, y_m=.1, size=.30, is_visible=True)
    node.obstacles['static'] = Obj(header=header, obstacles=[obs])
    node.poll()
    node.drive.publish.assert_called_once()
    assert node.drive.publish.call_args.args[0].drive.speed == 0.
    assert 'static obstacle in predicted braking path' in node.last_reason


def test_applied_command_requires_mux_echo():
    node = fake_node()
    node.mux = node.command(1.23456, .21)
    node.sent.append((5_000_000_000, 1.23456, .21, np.array([1.,.1])))
    assert node.previous_input() == pytest.approx([1.,.1])
    node.mux.drive.speed = 0.
    assert node.previous_input() is None


@pytest.fixture
def moving_node():
    """CAR controller and native solver, synthetic odometry, no DDS or actuators."""
    from jsnd_mpc.control import Control
    from jsnd_mpc.recovery_map import RecoveryMap

    node = fake_node()
    node.sim = False
    node.p = load_vehicle('jsnd_car')
    node.control = Control(node.p, hardware=True)
    node.c = node.control.cfg
    node.line = Obj(path=lambda data, mode: data)
    node.recovery_map = RecoveryMap(np.array([-2., -2.]), .05, np.zeros((90, 130), dtype=bool))
    node.ready, node.body, node._context = Mock(), Mock(), Mock()
    node.pair.check = Mock()
    node.pair.ahead = lambda t, z: z[None]   # no steering delay
    node.need_reset = False
    node.now = 5_000_000_000
    node.get_clock = lambda: Obj(now=lambda: Time(nanoseconds=node.now))

    def submit(function, *args):
        future = Future()
        try:
            future.set_result(function(*args))
        except Exception as exc:
            future.set_exception(exc)
        return future

    def strategy(speed=1., mode='GB_TRACK'):
        header = Obj(stamp=Time(nanoseconds=node.now).to_msg(), frame_id='map')
        points = [Obj(x_m=i*.1, y_m=0., s_m=i*.1, psi_rad=0., vx_mps=speed,
                      kappa_radpm=0., d_left=1., d_right=1., ax_mps2=0.) for i in range(40)]
        return Obj(header=header, state=mode, local_wpnts=points)

    def start_cycle(vx=1.):
        if node.sent:
            node.mux = node.drive.publish.call_args.args[0]
        node.now += 25_000_000
        node.strategy = strategy()
        node.pair.latest = node.now, np.array([0., 0., 0., vx, 0., 0., 0.])
        node.tick()

    node.pool = Obj(submit=submit)
    node.next_cycle = start_cycle
    node.new_strategy = strategy
    # Approaching a 1 m/s limit from above. An accelerating input whose
    # slew bound forces further acceleration is tested separately.
    for vx in (1.2, 1.15, 1.1):
        start_cycle(vx)
        node.poll()
        assert node.last_reason is None
    return node


def test_mux_confirmed_history_bridges_one_failure_only(moving_node):
    node = moving_node
    node.control.line_solver = Obj(assess=Mock(wraps=node.control.line_solver.assess),
                              solve=Mock(side_effect=RuntimeError('acados SQP_RTI status 4 pass 2')))
    node.next_cycle()
    node.poll()
    info = json.loads(node.info.publish.call_args.args[0].data)
    assert info['status'] == 'fallback', info
    assert node.control.line_solver.assess.call_count == 3
    assert 0 < info['speed'] <= 1.
    assert node.summary.take()['fallback_commands'] == 1
    node.next_cycle()
    node.poll()
    assert node.control.line_solver.assess.call_count == 3
    assert node.drive.publish.call_args.args[0].drive.speed == 0.
    assert not node.plans and node.pending_plan is None


@pytest.mark.parametrize('change', ['mux', 'obstacle', 'late', 'stale_plan'])
def test_fallback_revalidated_at_publication(moving_node, change):
    node = moving_node
    node.control.line_solver = Obj(assess=node.control.line_solver.assess,
                              solve=Mock(side_effect=RuntimeError('acados SQP_RTI status 4 pass 2')))
    node.next_cycle()
    assert node.job.future.result()['fallback_age_ns'] is not None
    if change == 'mux':
        node.mux.drive.speed = 0.
    elif change == 'obstacle':
        obs = Obj(x_m=.2, y_m=.0, size=.3, is_visible=True)
        node.obstacles['static'] = Obj(header=node.strategy.header, obstacles=[obs])
    elif change == 'late':
        node.job.start -= .017
    else:
        node.now += 80_000_000
    node.poll()
    assert node.drive.publish.call_args.args[0].drive.speed == 0.
    assert not node.plans


@pytest.mark.parametrize('change', ['state', 'cap', 'second_change', 'expired'])
def test_retry_uses_new_strategy_and_original_deadline(moving_node, change):
    node = moving_node
    node.next_cycle()
    start = node.job.start
    count = node.drive.publish.call_count
    node.now += 1_000_000
    node.strategy = node.new_strategy(.8, 'OVERTAKE' if change == 'state' else 'GB_TRACK')
    node.poll()
    assert node.drive.publish.call_count == count
    assert node.job.start == start and node.job.retried
    if change == 'second_change':
        node.strategy = node.new_strategy(.6)
    if change == 'expired':
        node.job.start -= .017
    node.poll()
    speed = node.drive.publish.call_args.args[0].drive.speed
    if change in ('expired', 'second_change'):
        assert speed == 0.
    else:
        assert 0. < speed <= .800001, node.last_reason
        assert node.summary.take()['replanned_for'].total() == 1


def test_car_ramp_uses_last_confirmed_speed():
    node = fake_node()
    node.sim = False
    node.need_reset = False
    node.pair.latest = (5_000_000_000, np.zeros(7))
    node.pair.ahead = lambda t, z: z[None]
    node.check = Mock(return_value=None)
    node.recovery_map = object()
    node.pool = Mock()
    node.control = Obj(last=np.zeros(2), speed_target=.30, run=Mock())
    node.mux = node.command(.26, 0.)
    node.sent.append((5_000_000_000, .26, 0., np.array([2., 0.])))
    node.tick()
    node.pool.submit.assert_called_once()
    assert node.control.speed_target == pytest.approx(.26)


def test_car_marker():
    marker = footprint(Time(seconds=5).to_msg(), np.zeros(7), load_vehicle('jsnd_car'))
    assert (marker.scale.x,marker.scale.y) == (.53,.29)
    assert (marker.pose.position.x, marker.pose.position.y) == pytest.approx((.018, 0.))
    assert marker.header.frame_id == 'map'


def test_pitwall_reports_controller_changes_without_sending_commands():
    node = fake_node()
    node.meta, node.events = Mock(), Mock()
    node.events.get_subscription_count.return_value = 1
    node.metadata, node.last_event = '{}', None
    node.stop('local path too far or behind')
    node.drive.reset_mock()
    node.report_status()
    assert node.last_reason in node.events.publish.call_args.args[0].data
    node.report_status()
    node.events.publish.assert_called_once()
    node.last_reason = None
    node.sent.append((5_000_000_000, 1., .0, np.zeros(2)))
    node.report_status()
    assert 'MPCC ready' in node.events.publish.call_args.args[0].data
    node.recovering = True
    node.report_status()
    assert 'MPCC low-speed re-entry' in node.events.publish.call_args.args[0].data
    node.drive.publish.assert_not_called()


def test_mpcc_generated_messages_and_nonblocking_worker():
    from concurrent.futures import ThreadPoolExecutor
    from pathlib import Path
    from f110_msgs.msg import BehaviorStrategy, Wpnt, WpntArray
    from jsnd_mpc.control import Control
    from jsnd_mpc.recovery_map import RecoveryMap

    node = fake_node()
    node.control = Control(node.p)
    node.c = node.control.cfg
    node.mux = None
    node.ready = Mock()
    node.body = Mock()
    node._context = Mock()
    node.line = None
    src = Path(__file__).resolve().parents[2]/'stack_master/maps/test0/global_waypoints.json'
    points = json.loads(src.read_text())['global_traj_wpnts_iqp']['wpnts']
    line = WpntArray(wpnts=[Wpnt(**p) for p in points])
    node.track(line)
    start = line.wpnts[0]
    z = np.array([start.x_m, start.y_m, start.psi_rad, 0., 0., 0., 0.])
    msg = BehaviorStrategy(state='GB_TRACK', local_wpnts=line.wpnts[:80])
    msg.header.stamp = Time(seconds=5).to_msg()
    node.behavior(msg)
    node.pair.latest = (5_000_000_000, z)
    node.recovery_map = RecoveryMap(np.array([-2., -2.]), .05, np.zeros((220, 500), dtype=bool))
    node.need_reset = False
    with ThreadPoolExecutor(max_workers=1) as node.pool:
        node.tick()
        node.job.future.result(timeout=1.)
        node.poll()
    result = json.loads(node.info.publish.call_args.args[0].data)
    assert result['status'] == 'feasible', result
    assert result['controller'] == 'MPCC' and result['theta_m'] > 0.
    assert len(node.pred.publish.call_args.args[0].poses) == 21
    preview = node.markers.publish.call_args.args[0]
    trajectory, *rings, label = deserialize_message(serialize_message(preview), MarkerArray).markers
    assert len(rings) == 20 and label.text.startswith('+1.48s')
    assert [(p.x, p.y) for p in trajectory.points] == [
        (p.pose.position.x, p.pose.position.y) for p in node.pred.publish.call_args.args[0].poses]
    assert node.drive.publish.call_args.args[0].drive.speed > 0.
    node.track(WpntArray())
    assert node.line is None
    assert node.drive.publish.call_args.args[0].drive.speed == 0.
    assert node.markers.publish.call_args.args[0].markers[0].action == Marker.DELETEALL


def test_preview_geometry_uses_integrated_states_and_expires():
    states = np.zeros((3, 7))
    states[:, :2] = [[1., 2.], [1.1, 2.], [1.1, 2.4]]
    states[-1, 3:5] = [3., 4.]
    ts = Time(seconds=17).to_msg()
    markers = prediction_markers(ts, states, [.05, .1], .4, .3).markers
    line, first, second, label = markers
    assert len({(m.ns, m.id) for m in markers}) == len(markers)
    for m in markers:
        assert m.header.frame_id == 'map' and m.header.stamp == ts
        assert m.lifetime.nanosec > 0 and m.color.a > 0
    assert line.type == first.type == second.type == Marker.LINE_STRIP
    assert first.pose.position.x == pytest.approx(1.05)
    assert second.pose.position.y == pytest.approx(2.2)
    assert first.points[0] == first.points[-1]
    assert first.points[0].x == pytest.approx(.3)
    assert second.points[0].x == pytest.approx(.45)
    assert label.type == Marker.TEXT_VIEW_FACING and label.text == '+0.15s\n5.0m/s'


def test_preview_is_optional_and_independent_of_commands():
    node = fake_node()
    node.markers.get_subscription_count.return_value = 0
    node.show_prediction(Time(seconds=2).to_msg(), np.zeros((3, 7)))
    node.markers.publish.assert_not_called()
    node.markers.get_subscription_count.return_value = 1
    node.markers.publish.side_effect = RuntimeError('display unavailable')
    node.show_prediction(Time(seconds=2).to_msg())
    node.drive.publish.assert_not_called()


@pytest.mark.parametrize('limit', [1., .15])
def test_retry_while_pulling_away_keeps_the_speed_command(moving_node, limit):
    node = moving_node
    for _ in range(6):                     # wheels still slow, command ramps up
        node.next_cycle(.1)
        node.poll()
    before = node.drive.publish.call_args.args[0].drive.speed
    assert before > .5
    node.next_cycle(.1)
    node.now += 1_000_000
    node.strategy = node.new_strategy(limit, 'OVERTAKE')
    node.poll()
    node.poll()
    assert node.job.retried and node.last_reason is None
    speed = node.drive.publish.call_args.args[0].drive.speed
    if limit == 1.:
        assert speed >= before-1e-6        # a changed plan alone is no reason to slow down
    else:
        assert 0. < speed <= limit+1e-6    # a new low cap still applies at once


def test_moved_path_is_solved_again_instead_of_slowing_down(moving_node):
    node = moving_node
    for _ in range(6):
        node.next_cycle(.1)
        node.poll()
    before = node.drive.publish.call_args.args[0].drive.speed
    node.next_cycle(.1)
    node.now += 1_000_000
    node.strategy = node.new_strategy()
    for w in node.strategy.local_wpnts:
        w.y_m = .15
    node.poll()
    node.poll()
    assert node.job.retried and node.last_reason is None
    assert node.drive.publish.call_args.args[0].drive.speed >= before-1e-6
    assert node.summary.take()['replanned_for'] == {'strategy path changed during solve': 1}
    # A second move within the same cycle still falls back to slowing down.
    node.next_cycle(.1)
    for y in (0., .15):
        node.now += 1_000_000
        node.strategy = node.new_strategy()
        for w in node.strategy.local_wpnts:
            w.y_m = y+.15*(y == 0.)*2
        node.poll()
    assert node.drive.publish.call_args.args[0].drive.speed <= .1


def trailing(node, x, static=True):
    msg = node.new_strategy(1.2, 'TRAILING')
    msg.trailing_targets = [Obj(x_m=x, y_m=.6, size=.3, s_center=x, vs=0., is_static=static, is_visible=True)]
    node.length = 20.
    node.frenet = Obj(header=msg.header, pose=Obj(pose=Obj(position=Obj(x=0.))), twist=Obj(twist=Obj(linear=Obj(x=1.))))
    return msg


@pytest.mark.parametrize('driven', ['OVERTAKE', 'GB_TRACK'])
@pytest.mark.parametrize('seen', ['fresh', 'stale', 'missing'])
def test_blocked_path_slows_down_instead_of_stopping(moving_node, seen, driven):
    node = moving_node
    node.hold = AvoidHold(node.c, node.p.width)
    node.next_cycle()
    node.poll()
    node.mux = node.drive.publish.call_args.args[0]
    node.now += 1_000_000
    node.behavior(node.new_strategy(1.2, driven))
    assert node.hold.path is not None and node.hold.line == (driven == 'GB_TRACK')
    node.now += 24_000_000
    msg = trailing(node, 1.2)
    boxes = msg.trailing_targets + [Obj(x_m=3., y_m=0., size=.3, is_static=True)]
    age = 300_000_000 if seen == 'stale' else 0
    header = Obj(stamp=Time(nanoseconds=node.now-age).to_msg(), frame_id='map')
    node.tracked = None if seen == 'missing' else Obj(header=header, obstacles=boxes)
    node.pair.latest = node.now, np.array([0., 0., 0., 1., 0., 0., 0.])
    node.behavior(msg)
    node.tick()
    node.poll()
    cmd = node.drive.publish.call_args.args[0]
    if seen == 'fresh':
        assert node.held and cmd.drive.speed > .8 and node.last_reason is None
    else:
        assert not node.held and cmd.drive.speed == 0. and cmd.header.frame_id == OBSTACLE_WAIT


def test_wait_ends_only_after_the_way_stays_clear(moving_node, monkeypatch):
    import jsnd_mpc.node as module
    node = moving_node
    clock = Obj(t=monotonic())
    monkeypatch.setattr(module, 'monotonic', lambda: clock.t)
    node.hold = AvoidHold(node.c, node.p.width)

    def cycle(msg):
        node.now += 25_000_000
        clock.t += .025
        msg.header.stamp = Time(nanoseconds=node.now).to_msg()
        if node.frenet:
            node.frenet.header = msg.header
        node.pair.latest = node.now, np.array([0., 0., 0., 0., 0., 0., 0.])
        node.behavior(msg)
        node.tick()
        node.job.start = clock.t      # no wall time passes in this test
        node.poll()
        return node.drive.publish.call_args.args[0]

    for _ in range(3):
        cmd = cycle(trailing(node, 1.5))
        assert cmd.drive.speed == 0. and cmd.header.frame_id == OBSTACLE_WAIT and node.waiting
    # A short detection dropout does not start the car.
    for _ in range(5):
        assert cycle(node.new_strategy()).drive.speed == 0.
    cycle(trailing(node, 1.5))
    commands = [cycle(node.new_strategy()) for _ in range(20)]
    moving = [i for i, c in enumerate(commands) if c.drive.speed > 0.]
    assert moving and moving[0] >= 11 and not node.waiting
    assert commands[-1].header.frame_id == ''
    # A fault is never a wait.
    node.pair.latest = node.now-200_000_000, node.pair.latest[1]
    node.tick()
    cmd = node.drive.publish.call_args.args[0]
    assert cmd.drive.speed == 0. and cmd.header.frame_id == '' and not node.waiting
