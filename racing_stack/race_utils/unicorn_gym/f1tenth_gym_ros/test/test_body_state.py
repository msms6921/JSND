"""Gym observation reconstruction from position derivatives."""
from math import cos, sin

import pytest

from f1tenth_gym_ros.body_state import body_state


@pytest.mark.parametrize('speed,beta', [(0, 0.2), (0.49, -0.2), (0.5, -0.2), (2, 0.2)])
def test_world_derivative(speed, beta):
    yaw = 0.75
    vx, vy, r, delta = body_state([1, 2, -0.1, speed, yaw, -0.4, beta])
    direction = yaw if speed < 0.5 else yaw + beta
    assert vx*cos(yaw) - vy*sin(yaw) == pytest.approx(speed*cos(direction))
    assert vx*sin(yaw) + vy*cos(yaw) == pytest.approx(speed*sin(direction))
    assert (r, delta) == (-0.4, -0.1)
