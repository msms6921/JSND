#!/usr/bin/env python3
"""Offline algorithm benchmark. No ROS context, topic publication or mux arming.

Use the original F1TENTH Gym dynamics, PID, steering buffer, LiDAR and collision
test. Supply both controllers the same GB_TRACK task derived from test0 IQP.
This is not a wall-clock replay or a full state-machine / DDS benchmark.
"""
import argparse
from collections import Counter
from inspect import signature
import json
from pathlib import Path
from time import perf_counter
from types import SimpleNamespace

import numpy as np
import yaml

from f1tenth_gym_ros import numba_free  # noqa: F401  same backend as gym_bridge
from f1tenth_gym_ros.body_state import body_state
import gymnasium as gym


STACK = Path(__file__).resolve().parents[2] / 'stack_master'
CONFIG = STACK / 'config'
MAP = STACK / 'maps' / 'test0'
GYM_HZ = 80
CONTROL_HZ = 50
MAX_SECONDS = 60


def settings(file):
    return yaml.safe_load((CONFIG / file).read_text())


def load_grid():
    from PIL import Image
    from jsnd_mpc.recovery_map import RecoveryMap
    meta = yaml.safe_load((MAP / 'test0.yaml').read_text())
    x, y, yaw = meta['origin']
    if yaw != 0:
        raise ValueError('expected axis-aligned test0 map')
    with Image.open(MAP / meta['image']) as image:
        cells = np.flipud(np.asarray(image.convert('L'))) < 128
    origin = SimpleNamespace(position=SimpleNamespace(x=x, y=y, z=0.), orientation=SimpleNamespace(x=0., y=0., z=0., w=1.))
    info = SimpleNamespace(resolution=meta['resolution'], width=cells.shape[1], height=cells.shape[0],
              origin=origin)
    return RecoveryMap.from_msg(SimpleNamespace(header=SimpleNamespace(frame_id='map'), info=info,
                                   data=100 * cells.ravel()))


def make_gym():
    sim = settings('SIM/sim.yaml')['bridge']['ros__parameters']
    return gym.make(
        'f110_gym:f110-v0', map=str(MAP / 'test0'), map_ext=sim['map_img_ext'],
        params=settings('SIM/dynamics.yaml'), num_agents=2, timestep=1 / GYM_HZ,
        num_beams=sim['scan_beams'], scan_fov=sim['scan_fov'], disable_env_checker=True)


class Track:
    def __init__(self, speed_cap=None, *, sectors=False):
        iq = json.loads((MAP / 'global_waypoints.json').read_text())['global_traj_wpnts_iqp']
        self.points = [SimpleNamespace(**w) for w in iq['wpnts']]
        if sectors:
            from sector_tuner.sector_tuner import SectorTuner
            params = yaml.safe_load((MAP / 'speed_scaling.yaml').read_text())['speed_sector_tuner']['ros__parameters']
            tuner = SimpleNamespace(sectors_params=params, n_sectors=params['n_sectors'])
            SectorTuner.apply_phase_multiplier(tuner)
            for i, w in enumerate(self.points):
                w.vx_mps *= SectorTuner.get_vel_scaling(tuner, i)
        if speed_cap is not None:
            for w in self.points:
                w.vx_mps = min(speed_cap, w.vx_mps)
        # The final test0 IQP point duplicates the first and closes the polyline.
        self.xy = np.array([[w.x_m, w.y_m] for w in self.points])
        assert np.allclose(self.xy[0], self.xy[-1])
        self.dxy = np.diff(self.xy, axis=0)
        self.ds = np.linalg.norm(self.dxy, axis=1)
        self.s = np.r_[0., np.cumsum(self.ds)]
        self.length = self.s[-1]
        self.n = settings('state_machine_params.yaml')['state_machine']['ros__parameters']['n_loc_wpnts']

    def project(self, pos):
        offsets = pos - self.xy[:-1]
        frac = np.clip(np.sum(offsets * self.dxy, axis=1) / self.ds**2, 0., 1.)
        dist = np.linalg.norm(offsets - frac[:, None] * self.dxy, axis=1)
        j = np.argmin(dist)
        s = self.s[j] + self.ds[j] * frac[j]
        nearest = (j + int(frac[j] >= 0.5)) % len(self.ds)
        return s, dist[j], nearest

    def strategy(self, start):
        pts = [self.points[(start + i) % len(self.ds)] for i in range(self.n)]
        return SimpleNamespace(state='GB_TRACK', local_wpnts=pts, trailing_targets=[])


class PurePursuit:
    """Match controller_manager's race YAML overlay, fallback and input order."""
    def __init__(self, track):
        from controller.combined.src.Controller import Controller
        from frenet_conversion.frenet_converter import FrenetConverter

        params = {}
        for path in ('controller.yaml', 'dynamic_controller.yaml'):
            params.update(settings(path)['controller_manager']['ros__parameters'])
        kwargs = {k: v for k, v in params.items() if k in signature(Controller).parameters}
        kwargs.setdefault('wheelbase', 0.321)
        converter = FrenetConverter(*track.xy.T)
        self.impl = Controller(**kwargs, loop_rate=CONTROL_HZ, converter=converter)
        self.length = track.points[-1].s_m

    def run(self, z, strategy):
        path = np.array([
            [w.x_m, w.y_m, w.vx_mps, min(w.d_left, w.d_right) / (w.d_left + w.d_right),
             w.s_m, w.kappa_radpm, w.psi_rad, w.ax_mps2, w.d_m]
            for w in strategy.local_wpnts])
        # PP receives the original scalar Gym speed in odom.linear.x.
        result = self.impl.main_loop(strategy.state, z[None, :3], path, np.hypot(*z[3:5]),
                                     None, None, np.zeros(10), self.length)
        return {'speed': result[0], 'steer': result[3]}


def observe(agent):
    raw = agent.state
    return np.array([raw[0], raw[1], np.arctan2(np.sin(raw[4]), np.cos(raw[4])),
                     *body_state(raw)])


def rms(x):
    return float(np.sqrt(np.mean(np.square(x))))


def summarize_predictions(observations, predictions):
    # Offline evaluation only. Interpolate measured values to the exact
    # prediction time (20 ms = 1.6 Gym steps). No future input to a controller.
    t, predicted, controls = zip(*predictions)
    t = np.asarray(t)
    pred, u = np.asarray(predicted), np.asarray(controls)
    z = np.asarray(observations)
    delay = GYM_HZ / CONTROL_HZ
    i = t + int(delay)
    keep = i + 1 < len(z)
    if not np.any(keep):
        return {}
    i = i[keep]
    z0 = z[t[keep]]
    z1 = z[i] + (delay % 1) * (z[i + 1] - z[i])
    err = z1 - pred[keep]
    a_meas = (np.linalg.norm(z1[:, 3:5], axis=1)
              - np.linalg.norm(z0[:, 3:5], axis=1)) * CONTROL_HZ
    a_model = (np.linalg.norm(pred[keep, 3:5], axis=1)
               - np.linalg.norm(z0[:, 3:5], axis=1)) * CONTROL_HZ
    return dict(samples=len(i),
                vx_rmse_mps=rms(err[:, 3]), vy_rmse_mps=rms(err[:, 4]),
                r_rmse_radps=rms(err[:, 5]), delta_rmse_rad=rms(err[:, 6]),
                speed_accel_rmse_mps2=rms(a_meas - a_model),
                speed_accel_vs_cmd_rmse_mps2=rms(a_meas - u[keep, 0]),
                steer_rate_rmse_radps=rms(err[:, 6] * CONTROL_HZ))


def run(mode, profile, speed_cap=None, laps_target=1, *, sectors=False):
    track = Track(speed_cap, sectors=sectors)
    target = laps_target*track.length
    limits = {}
    if mode == 'mpc':
        from jsnd_mpc.vehicle import load_vehicle
        from jsnd_mpc.control import Control
        from jsnd_mpc.model import tire_forces
        vehicle = load_vehicle(profile)
        from jsnd_mpc.reference import RacingLine
        ctrl = Control(vehicle, speed_cap=speed_cap)
        limits = dict(recovery_map=load_grid(), track=RacingLine(track.points))
    else:
        ctrl = PurePursuit(track)
    env = make_gym()
    first = track.points[0]
    poses = [[first.x_m, first.y_m, first.psi_rad], [1000., 1000., 0.]]
    env.reset(poses=np.array(poses))
    agent = env.unwrapped.sim.agents[0]
    observations = [observe(agent)]
    progress, previous_s = 0., 0.
    measured_margin = float('inf')
    geometry = settings('SIM/dynamics.yaml')
    length, width = geometry['length'], geometry['width']
    times, lateral, speed_error, speeds, steer = [], [], [], [], []
    predictions, solver_times, margins = [], [], []
    corners = {'left': [], 'right': []}
    failures = Counter()
    collision = False
    try:
        for k in range(laps_target * MAX_SECONDS * CONTROL_HZ):
            z = observations[-1]
            _, error, idx = track.project(z[:2])
            strategy = track.strategy(idx)
            w = strategy.local_wpnts[0]
            # Geometric side clearance at the nearest IQP tangent, separate
            # from Gym's collision flag and the predicted swept-map veto.
            heading = z[2]-w.psi_rad
            lateral_offset = (z[1]-w.y_m)*np.cos(w.psi_rad)-(z[0]-w.x_m)*np.sin(w.psi_rad)
            half = .5*(width*abs(np.cos(heading))+length*abs(np.sin(heading)))
            measured_margin = min(measured_margin, w.d_left-lateral_offset-half, w.d_right+lateral_offset-half)
            lateral.append(error)
            speeds.append(agent.state[3])
            speed_error.append(agent.state[3] - w.vx_mps)
            tic = perf_counter()
            try:
                cmd = ctrl.run(z, strategy, **limits)
            except (RuntimeError, ValueError, TimeoutError) as exc:
                if mode != 'mpc':
                    raise
                failures[str(exc)] += 1
                ctrl.reset()
                cmd = {'steer': 0., 'speed': 0.}
            times.append(1000 * (perf_counter() - tic))
            steer.append(cmd['steer'])
            if 'states' in cmd:
                predictions.append((len(observations) - 1, cmd['states'][1].copy(), cmd['u'].copy()))
                solver_times.append(cmd['solve_ms'])
                margins.append(cmd['min_margin_m'])
                if z[3] >= vehicle.high and abs(w.kappa_radpm) > 0.2:
                    _, _, fyf, fyr = tire_forces(z, vehicle)
                    side = 'left' if w.kappa_radpm > 0 else 'right'
                    corners[side].append([z[3], z[4], z[5], fyf, fyr])

            # Zero-order hold between controller decisions at floor(k*80/50).
            action = np.array([[cmd['steer'], cmd['speed']], [0., 0.]])
            for _ in range((k + 1) * GYM_HZ // CONTROL_HZ - k * GYM_HZ // CONTROL_HZ):
                obs, _, _, _ = env.step(action)
                observations.append(observe(agent))
                collision = bool(obs['collisions'][0])
                s, _, _ = track.project(agent.state[:2])
                progress += (s - previous_s + track.length / 2) % track.length - track.length / 2
                previous_s = s
                if collision or progress >= target:
                    break
            if collision or progress >= target:
                break
    finally:
        env.close()

    elapsed = (len(observations) - 1) / GYM_HZ
    laps = int(progress/track.length)
    result = dict(controller=mode, algorithm='MPCC' if mode=='mpc' else 'PP', sectors=sectors,
                  min_observed_iqp_margin_m=measured_margin, laps=laps, collision=collision, elapsed_s=elapsed,
                  speed_cap_mps=speed_cap, lap_time_s=elapsed/laps if laps==laps_target else None, progress_m=progress, decisions=len(times),
                  speed_mean_mps=np.mean(speeds), speed_peak_mps=max(speeds), lateral_rms_m=rms(lateral),
                  lateral_max_m=max(lateral), speed_rmse_mps=rms(speed_error),
                  steer_cmd_total_variation_rad=np.abs(np.diff(steer)).sum(),
                  steer_measured_total_variation_rad=np.abs(np.diff(np.asarray(observations)[:, 6])).sum(),
                  compute_ms_p99=float(np.percentile(times,99)),
                  compute_ms_p50_p95_max=np.percentile(times, [50, 95, 100]).tolist(),
                  period_overrun_fraction=np.mean(np.array(times) > 1000 / CONTROL_HZ),
                  failures=sum(failures.values()), failure_reasons=failures)
    if mode == 'mpc':
        result['profile'] = profile
        if predictions:
            result['min_predicted_margin_m'] = min(margins)
            result['first_step'] = summarize_predictions(observations, predictions)
            result['solve_ms_p50_p95_max'] = np.percentile(solver_times, [50, 95, 100]).tolist()
        for side, data in corners.items():
            if data:
                result[side] = dict(samples=len(data), **dict(zip(
                    ['vx_mps', 'vy_mps', 'r_radps', 'Fyf_N', 'Fyr_N'], np.mean(data, axis=0))))
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--controller', choices=['pure_pursuit', 'mpc', 'both'], default='both')
    parser.add_argument('--profile', choices=['sim', 'jsnd_car'], default='sim')
    parser.add_argument('--speed-cap', choices=['none', '2', '3', '4'], default='none',
                        help='Apply an optional comparison cap to both controllers and the IQP line.')
    parser.add_argument('--laps', type=int, choices=range(1,11), default=1)
    parser.add_argument('--sectors', action='store_true', help='Use test0 sector speed scaling.')
    args = parser.parse_args()
    modes = ['pure_pursuit', 'mpc'] if args.controller == 'both' else [args.controller]
    cap = None if args.speed_cap == 'none' else int(args.speed_cap)
    print(json.dumps([run(m, args.profile, cap, args.laps, sectors=args.sectors)
                      for m in modes], indent=2, allow_nan=False))
