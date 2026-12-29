"""Obstacles behind the car must not enter the interest window on short tracks."""
from types import SimpleNamespace as NS

import pytest

from state_machine.state_machine_node import StateMachine


@pytest.mark.parametrize('cur_s, s_start, length, kept', [
    (1.66, 20.74, 21.15, False),  # 12_29_2: about 2 m behind, across the seam
    (6.66, 4.66, 21.15, False),   # behind, same lap
    (6.66, 10.96, 21.15, True),   # ahead
    (20.50, 1.00, 21.15, True),   # ahead across the seam
    (0.00, 19.00, 100.0, True),   # long track keeps the configured horizon
    (0.00, 21.00, 100.0, False),
])
def test_interest_window(cur_s, s_start, length, kept):
    node = NS(timetrials_only=False, cur_s=cur_s, track_length=length, interest_horizon_m=20.0)
    obs = NS(s_start=s_start)
    StateMachine.obstacle_perception_cb(node, NS(obstacles=[obs]))
    assert node.obstacles_in_interest == ([obs] if kept else [])
