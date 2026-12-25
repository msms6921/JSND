"""Ground truth in Gym's body frame (+x forward, +y left, CCW positive)."""
from math import cos, sin


def body_state(state):
    """Return vx, vy, yaw rate, steering (m/s, m/s, rad/s, rad).

    vehicle_dynamics_st integrates X,Y along yaw+beta. Its kinematic
    branch uses yaw alone, even if a previous beta remains in state[6].
    """
    speed = float(state[3])
    beta = float(state[6]) if speed >= 0.5 else 0.0
    return [speed * cos(beta), speed * sin(beta), float(state[5]), float(state[2])]
