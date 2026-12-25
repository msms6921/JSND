#!/usr/bin/env python3
"""Offline recovery trials on test0 in the original Gym.

No ROS, mux arming, moving obstacles or real-time scheduling. GB_TRACK comes
from the IQP polyline. Wall checks sample a centered rectangle, taking the
larger of Gym and profile dimensions along each axis. These checks include
the reset pose but do not establish continuous clearance. Gym collision flags
use SIM physics for both profiles. Settling is measured over this finite trial.
"""
import argparse
from collections import Counter
import json

import numpy as np
from jsnd_mpc.reference import RacingLine

from gym_compare import CONTROL_HZ, GYM_HZ, load_grid, Track, make_gym, observe, settings
from jsnd_mpc.control import Control
from jsnd_mpc.vehicle import load_vehicle


def starts(track, moving=False):
    sim = settings('SIM/sim.yaml')['bridge']['ros__parameters']
    yield 'sim_yaml', [sim['sx'], sim['sy'], sim['stheta']]
    # IQP 0 is a left turn. 63 is nearly straight with room on both sides.
    # Only test the intentional wall overlap and distance veto from rest.
    corner = (-.5, -.75, -1.) if moving else (-.5, -.75, -1., -1.19, -1.20, .5, -1.5)
    for idx, offsets in [(0, corner), (63, (-.5, .5))]:
        w = track.points[idx]
        for d in offsets:
            side = 'left' if d > 0 else 'right'
            yield f'iqp_{idx}_{side}_{abs(d):.2f}m', [
                w.x_m - d * np.sin(w.psi_rad), w.y_m + d * np.cos(w.psi_rad), w.psi_rad]


def trial(env, track, grid, p, pose, initial_speed=0.):
    ctrl = Control(p)
    line = RacingLine(track.points)
    env.reset(poses=np.array([pose, [1000., 1000., 0.]]))
    agent = env.unwrapped.sim.agents[0]
    agent.state[3] = initial_speed  # Gym's scalar V, with zero slip and yaw rate
    z = observe(agent)
    observations = [z]
    failures = Counter()
    collision = False
    recovery_count = 0
    tracking = False
    peak_recovery_speed = peak_speed = 0.
    for k in range(6 * CONTROL_HZ):
        _, _, idx = track.project(z[:2])
        try:
            cmd = ctrl.run(z, track.strategy(idx), track_length=track.points[-1].s_m,
                           recovery_map=grid, track=line)
            speed, steer = cmd['speed'], cmd['steer']
            tracking = not cmd['recovering'] and speed > 0.
            if cmd['recovering']:
                recovery_count += 1
                peak_recovery_speed = max(peak_recovery_speed, speed)
        except (ValueError, RuntimeError, TimeoutError) as exc:
            tracking = False
            failures[str(exc)] += 1
            ctrl.reset(keep_recovery=True)
            speed = steer = 0.
        peak_speed = max(peak_speed, speed)
        action = np.array([[steer, speed], [0., 0.]])
        for _ in range((k + 1) * GYM_HZ // CONTROL_HZ - k * GYM_HZ // CONTROL_HZ):
            obs, _, _, _ = env.step(action)
            z = observe(agent)
            observations.append(z)
            if obs['collisions'][0]:
                collision = True
                break
        if collision:
            break

    errors = np.array([track.project(q[:2])[1] for q in observations])
    travel = np.r_[0., np.cumsum(np.linalg.norm(np.diff(observations, axis=0)[:, :2], axis=1))]
    outside = np.flatnonzero(errors > .10)
    start = int(outside[-1] + 1) if len(outside) else 0
    settled = (recovery_count > 0 and tracking and not collision
               and len(errors) - 1 - start >= GYM_HZ / 2)
    blocked = []
    for i, q in enumerate(observations):
        try:
            grid.check(np.array([q]), ctrl.body_length, ctrl.body_width)
        except ValueError:
            blocked.append(i)
    return dict(initial_pose=pose, initial_speed_mps=initial_speed,
                elapsed_s=(len(errors)-1)/GYM_HZ, collision=collision,
                wall_clear=not blocked, first_blocked_s=blocked[0]/GYM_HZ if blocked else None,
                decisions=k+1, recovery_decisions=recovery_count, failures=sum(failures.values()),
                failure_reasons=failures, peak_speed_cmd_mps=peak_speed,
                peak_recovery_speed_cmd_mps=peak_recovery_speed,
                max_abs_steering_rad=max(abs(q[6]) for q in observations),
                initial_error_m=errors[0], final_error_m=errors[-1],
                min_error_m=errors.min(), peak_error_m=errors.max(), travel_m=travel[-1],
                settle_s=start/GYM_HZ if settled else None,
                settle_travel_m=travel[start] if settled else None)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--profile', choices=['sim', 'jsnd_car'], default='sim')
    parser.add_argument('--initial-speed', type=float, default=0., help='initial Gym speed in m/s')
    args = parser.parse_args()
    p = load_vehicle(args.profile)
    if not 0. <= args.initial_speed <= Control(p).cfg['speed_max']:
        parser.error('initial speed outside MPCC bounds')
    track, grid, env = Track(speed_cap=2.), load_grid(), make_gym()
    try:
        results = {name: trial(env, track, grid, p, pose, args.initial_speed)
                   for name, pose in starts(track, moving=args.initial_speed > 0.)}
        print(json.dumps(dict(profile=p.profile, trials=results), indent=2, allow_nan=False))
    finally:
        env.close()
