"""Crossing the raceline at an angle is not being back on it."""
import os
import sys
from types import SimpleNamespace as Obj

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", ".."))

from state_machine.state_machine_node import StateMachine  # noqa: E402


@pytest.mark.parametrize("line, car, expected", [
    (0.0, 10.0, True), (0.0, 45.0, False), (0.0, -45.0, False),
    (179.0, -179.0, True), (-175.0, 150.0, False),
])
def test_heading_is_compared_with_the_raceline(line, car, expected):
    sm = StateMachine.__new__(StateMachine)
    sm.cur_s, sm.cur_d, sm.waypoints_dist, sm.num_glb_wpnts = 0.0, 0.0, 0.1, 10
    sm.cur_gb_wpnts = Obj(list=[Obj(psi_rad=np.deg2rad(line))] * 10)
    sm.current_position = [0.0, 0.0, np.deg2rad(car)]
    assert bool(sm._check_close_to_raceline_heading(20)) is expected
    assert bool(sm._check_close_to_raceline_heading()) is expected
