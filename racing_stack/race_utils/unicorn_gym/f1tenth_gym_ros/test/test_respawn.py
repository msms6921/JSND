"""Virtual obstacle recovery tests. No ROS node or network is started."""

import json
import math
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import cv2
import numpy as np
import pytest
import yaml

from f1tenth_gym_ros.respawn import respawn_pose


STACK = Path(__file__).resolve().parents[4] / 'stack_master'
MAP = STACK / 'maps/test0'


@pytest.fixture(scope='module')
def track():
    metadata = yaml.safe_load((MAP / 'test0.yaml').read_text())
    grid = np.flipud(cv2.imread(str(MAP / metadata['image']), cv2.IMREAD_GRAYSCALE))
    data = json.loads((MAP / 'global_waypoints.json').read_text())
    line = np.array([[w['x_m'], w['y_m'], w['psi_rad']]
                     for w in data['global_traj_wpnts_iqp']['wpnts']])
    return line, (grid, metadata['origin'][:2], metadata['resolution'])


def test_logged_collision_across_start_line(track):
    line, grid = track
    obstacles = [(.55, 5.24, .15), (2.17, 1.33, .15)]
    crash = line[8, :2]
    assert math.dist(crash, obstacles[1][:2]) < .44
    pose = respawn_pose(line, crash, obstacles, .29, .1016, *grid)
    assert pose is not None
    assert any(np.array_equal(pose, p) for p in line[-33:-12])
    assert math.dist(pose[:2], obstacles[1][:2]) > 2.


def test_gym_first_tick_after_respawn_at_every_waypoint(track):
    from f1tenth_gym_ros import numba_free  # noqa: F401
    import gymnasium as gym

    line, grid = track
    config = STACK / 'config/SIM'
    params = yaml.safe_load((config / 'dynamics.yaml').read_text())
    sim = yaml.safe_load((config / 'sim.yaml').read_text())['bridge']['ros__parameters']
    env = gym.make(
        'f110_gym:f110-v0', map=str(MAP / 'test0'), map_ext=sim['map_img_ext'],
        params=params, num_agents=2, timestep=1 / 80, num_beams=sim['scan_beams'],
        scan_fov=sim['scan_fov'], disable_env_checker=True)
    a, b = params['length'] / 2, params['width'] / 2
    try:
        # IQP's duplicate endpoint closes the circuit.
        for x, y in line[:-1, :2]:
            pose = respawn_pose(line, (x, y), [(x, y, .15)], a, b, *grid)
            assert pose is not None
            env.reset(poses=np.array([pose, [1000., 1000., 0.]]))
            obs, *_ = env.step(np.zeros((2, 2)))
            assert not obs['collisions'][0]
            assert math.hypot(obs['poses_x'][0] - x, obs['poses_y'][0] - y) > a + .15
    finally:
        env.close()


def test_obstacle_and_wall_reject_poses():
    # Ego at x=5. The first possible pose at x=3 overlaps a second obstacle.
    # At x=2, the car's front edge touches a blocked cell.
    line = np.array([[x, 1., 0.] for x in range(1, 6)])
    grid = np.full((40, 120), 255)
    grid[20, 45] = 0
    obstacles = [(5., 1., .15), (3., 1., .15)]
    pose = respawn_pose(line, (5., 1.), obstacles, .29, .1016, grid, (0., 0.), .05)
    np.testing.assert_equal(pose, line[0])


@pytest.mark.parametrize('failure', ['obstacles', 'bad_data', 'wall', 'outside', 'no_grid'])
def test_no_local_pose(failure):
    line = np.array([[x, 1., 0.] for x in range(7)])
    grid = np.full((40, 140), 255)
    obstacles = [(6., 1., .15)]
    if failure == 'obstacles':
        obstacles.extend((x, 1., .15) for x in range(2, 5))
    elif failure == 'bad_data':
        obstacles.append((float('nan'), 1., .15))
    elif failure == 'wall':
        grid[:] = 0
    elif failure == 'outside':
        grid = grid[:, :20]
    else:
        grid = None
    assert respawn_pose(line, (6., 1.), obstacles, .29, .1016, grid, (0., 0.), .05) is None


def test_blocked_bridge_holds_then_retries():
    from f1tenth_gym_ros.gym_bridge import GymBridge

    agent = SimpleNamespace(state=np.ones(7))
    bridge = SimpleNamespace(
        env=SimpleNamespace(unwrapped=SimpleNamespace(sim=SimpleNamespace(agents=[agent])),
                            reset=Mock(return_value=({}, 0., False, {}))),
        obs={'poses_x': [5.], 'poses_y': [1.]}, ego_half=.29, ego_half_width=.1016,
        _stat_obs=[(5., 1., .15)], _dyn_obs=[(2., 1., 1.)], ego_collision=True,
        ego_requested_speed=1., ego_steer=.2, _collision_ticks=150,
        _raceline=np.array([[x, 1., 0.] for x in range(1, 6)]),
        current_map_img=np.full((40, 120), 255), map_origin_x=0., map_origin_y=0.,
        map_resolution=.05, has_opp=False, OPP_PARK_POSE=[1000., 1000., 0.],
        get_logger=Mock())
    bridge._respawn_on_raceline = lambda x, y: GymBridge._respawn_on_raceline(bridge, x, y)
    GymBridge._check_collision(bridge)
    bridge.env.reset.assert_not_called()
    assert bridge.ego_collision and agent.state[3] == bridge.ego_requested_speed == 0.
    bridge._dyn_obs = []
    for _ in range(151):
        GymBridge._check_collision(bridge)
    bridge.env.reset.assert_called_once()
    assert not bridge.ego_collision
    assert bridge.ego_requested_speed == bridge.ego_steer == 0.
