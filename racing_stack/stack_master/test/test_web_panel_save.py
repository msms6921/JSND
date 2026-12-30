"""Exercise the web panel's save request without publishing to a vehicle."""
from pathlib import Path
import runpy
from unittest.mock import Mock

import pytest


ROOT = Path(__file__).resolve().parents[1]


@pytest.fixture
def panel(monkeypatch):
    panel = runpy.run_path(str(ROOT / 'web_panel/server.py'))
    runner = panel['RUNNER']
    runner.info = {'job': 'mapping'}
    runner.proc = Mock()
    runner.proc.poll.return_value = None
    command = Mock()
    command.return_value.returncode = 0
    monkeypatch.setattr(panel['subprocess'], 'run', command)
    return panel, command


def test_save_overrides_stale_shell(panel, monkeypatch):
    server, command = panel
    monkeypatch.setenv('CYCLONEDDS_URI', 'file:///missing/src/racing_stack/cyclonedds.xml')
    monkeypatch.setenv('RMW_IMPLEMENTATION', 'rmw_fastrtps_cpp')
    monkeypatch.setenv('ROS_DOMAIN_ID', '197')
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    server['save_map']()
    env = command.call_args.kwargs['env']
    assert env['CYCLONEDDS_URI'] == (ROOT.parent / 'cyclonedds.xml').as_uri()
    assert env['ROS_DOMAIN_ID'] == '173'
    assert env['RMW_IMPLEMENTATION'] == 'rmw_cyclonedds_cpp'
    assert env['ROS_AUTOMATIC_DISCOVERY_RANGE'] == 'SUBNET'
    assert 'ROS_LOCALHOST_ONLY' not in env


def test_save_timeout_keeps_mapping_running(panel):
    server, command = panel
    command.return_value.returncode = 124
    with pytest.raises(RuntimeError, match='맵 저장 요청 실패'):
        server['save_map']()
    assert '매핑을 종료하지 말고' in server['RUNNER'].log[-1]
    assert server['RUNNER'].running()
