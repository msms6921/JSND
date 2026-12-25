"""Check the web panel's race command without starting ROS or hardware."""
from pathlib import Path
import shlex
from unittest.mock import Mock

import pytest


@pytest.fixture
def panel(monkeypatch, tmp_path):
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1]))
    from web_panel import server

    (tmp_path / 'track').mkdir()
    runner = server.Runner()
    monkeypatch.setattr(server, 'MAPS_DIR', str(tmp_path))
    monkeypatch.setattr(server, 'subprocess', Mock())
    monkeypatch.setattr(server, 'threading', Mock())
    server.subprocess.Popen.return_value.poll.return_value = None
    return runner, server.subprocess.Popen


@pytest.mark.parametrize('selection,expected', [
    ({}, 'pure_pursuit'),
    ({'controller': 'pure_pursuit'}, 'pure_pursuit'),
    ({'controller': 'mpc'}, 'mpc'),
])
def test_race_controller_keeps_hardware_mode(panel, selection, expected):
    runner, popen = panel
    runner.start('race', 'track', dict(selection, localization='kiss', gp_predictor='false'))
    job = runner.status(0)['job']
    assert job['controller'] == expected
    args = shlex.split(popen.call_args.args[0][-1].split('&& exec ')[-1])
    assert args == shlex.split(job['cmd'])
    assert args[:4] == ['ros2', 'launch', 'stack_master', 'race.launch.xml']
    assert sorted(args[4:]) == sorted([
        'map:=track', 'sim:=false', f'controller:={expected}',
        'localization:=kiss', 'gp_predictor:=false',
    ])
    with pytest.raises(RuntimeError):
        runner.start('race', 'track', {})
    popen.assert_called_once()


@pytest.mark.parametrize('options', [
    {'sim': 'true'}, {'controller': 'mpcc'}, {'controller': ''},
    {'controller': 'mpc sim:=true'}, {'controller': 'mpc\n'},
])
def test_race_rejects_invalid_options_before_launch(panel, options):
    runner, popen = panel
    with pytest.raises(ValueError):
        runner.start('race', 'track', options)
    popen.assert_not_called()
