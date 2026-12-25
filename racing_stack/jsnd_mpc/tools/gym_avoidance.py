#!/usr/bin/env python3
"""Offline test0 replay of two static obstacles, without ROS initialization.

Use recorded obstacle positions and estimated first TRAILING gaps. Planning,
static path selection, overtake exit, velocity planning, MPCC and Gym run
in process. No perception pipeline, DDS, mux or recovery-spline publisher.
"""
import argparse
from collections import Counter, deque
from contextlib import redirect_stdout
import json
from pathlib import Path
import sys
from types import SimpleNamespace as Obj

import numpy as np
import yaml
from f110_msgs.msg import Obstacle, ObstacleArray
from rclpy.time import Time
from spliner.static_avoidance_node import GridFilter, StaticObstacleSpliner
from state_machine.state_machine_node import StateMachine, WaypointData
from state_machine.state_transitions import OvertakingTransition
from state_machine.states_types import StateType

import gym_compare as gym
from jsnd_mpc.control import Control
from jsnd_mpc.reference import RacingLine
from jsnd_mpc.safety import check_recovery_obstacles, check_static_path
from jsnd_mpc.vehicle import load_vehicle

# (x, y), gap at first TRAILING, cycles to first avoidance candidate.
# Estimate with 1.54 - .086*1.99 and 4.96 + .076*1.84 from the launch logs.
CASES = {'late': ((2.17, 1.33), 1.37, 1), 'early': ((12.39, 5.99), 5.10, 4)}
OVERLAY = yaml.safe_load((Path(__file__).resolve().parents[1]/'config/avoidance.yaml').read_text())


def obstacle(xy, converter):
    s, d = converter.get_frenet(*np.array(xy)[:, None]).ravel()
    obs = Obstacle(id=1, x_m=xy[0], y_m=xy[1], is_visible=True, is_static=True,
                   s_center=float(s), d_center=float(d), size=.30,
                   s_start=float(s-.15), s_end=float(s+.15),
                   d_right=float(d-.15), d_left=float(d+.15))
    msg = ObstacleArray(obstacles=[obs])
    msg.header.frame_id = 'map'
    return msg


class Planner(StaticObstacleSpliner):
    """Only call the numerical planner, without constructing a ROS node."""
    def __init__(self, track, grid):
        self.name = 'static_avoidance_planner'
        params = gym.settings(self.name + '.yaml')[self.name]['ros__parameters']
        params.update(OVERLAY[self.name]['ros__parameters'])
        for key, attr in self._PARAM_ATTRS.items():
            setattr(self, attr, params[key])
        self.last_side = self.last_side_obs_id = self.hint_obs = None
        self.latched_group = self.latched_move_start = None
        self.gb_cb(Obj(wpnts=track.points))
        self.gb_scaled_cb(self.gb_wpnts)
        self.converter = self.initialize_converter()
        self.map_filter = GridFilter()
        self.map_filter.kernel_size = self.kernel_size
        h, w = grid.blocked.shape
        origin = Obj(position=Obj(x=grid.origin[0], y=grid.origin[1]))
        info = Obj(origin=origin, width=w, height=h, resolution=grid.resolution)
        self.map_filter.map_callback(Obj(info=info, data=100*grid.blocked.ravel()))

    def get_logger(self):
        return Obj(info=lambda *a, **kw: None)

    def get_clock(self):
        return Obj(now=lambda: self.time)


class Selection(StateMachine):
    """Exercise the production static path cache and velocity/clearance checks."""
    def __init__(self, track, obs):
        p = gym.settings('state_machine_params.yaml')['state_machine']['ros__parameters']
        p.update(OVERLAY['state_machine']['ros__parameters'])
        self.params = Obj(**dict(p, racecar_version='SIM'))
        self._load_vehicle_dynamics()
        self.gb_ego_width_m = self.params.gb_ego_width_m
        self.overtake_min_closing_mps = self.params.overtake_min_closing_mps
        self.overtake_speed_scale = self.params.overtake_speed_scale
        self.cur_obstacles_in_interest = [obs]
        self.obstacles_prediction = []
        self.gb_wpnts = Obj(wpnts=track.points[:-1])
        self.cur_gb_wpnts = Obj(list=self.gb_wpnts.wpnts)
        self.max_s = track.points[-2].s_m
        self.track_length = track.points[-1].s_m
        self.wpnt_dist = track.points[1].s_m
        self.n_loc_wpnts = track.n
        path = gym.STACK.parent / 'state_machine/config/planners/static_avoidance_planner.yaml'
        self.static_config = yaml.safe_load(path.read_text())
        self.cur_static_avoidance_wpnts = WaypointData(self, 'static_avoidance_planner', False)
        self.static_overtaking_mode = True
        self.static_avoidance_wpnts = None
        self.committed = False
        self.waypoints_dist = self.wpnt_dist
        self.num_glb_wpnts = len(self.cur_gb_wpnts.list)
        self.obstacles = [obs]
        self.gb_horizon_m = self.params.gb_horizon_m
        self.overtaking_ttl_count = 0
        self.rate_hz = self.params.rate
        self.recovery_wpnts = None
        self.cur_recovery_wpnts = Obj(frozen=False)
        self.merged = False

    def get_planner_param(self, name, key):
        return self.static_config[key]

    def get_logger(self):
        return Obj(info=lambda *a, **kw: None)

    def now_sec(self):
        return self.time.nanoseconds*1e-9

    def select(self, strategy, obs, remaining, result):
        if self.merged:
            return
        if self.committed:
            if remaining <= obs.size/2:
                self.cur_obstacles_in_interest = []
            mode, source = OvertakingTransition(self)
            if mode != StateType.OVERTAKE:
                # StateMachine.loop publishes LOSTLINE as GB_TRACK with the
                # global path. Record that transition separately from a merge.
                result.update(merge_mode=mode.name, merge_offset_m=float(self.cur_d))
                if source != StateType.GB_TRACK:
                    raise RuntimeError(f'unmodelled path source {source}')
                self.merged, self.committed = True, False
                return
        else:
            self.committed = (self._static_path_available()
                              and self._check_free_frenet(self.cur_static_avoidance_wpnts))
        if self.committed:
            strategy.state = 'OVERTAKE'
            strategy.local_wpnts = self.get_splini_wpts()
        else:
            strategy.state = 'TRAILING'
            strategy.trailing_targets = [obs]


def min_distance(path, center):
    """Closest distance to any segment of the selected polyline."""
    dp = np.diff(path, axis=0)
    delta = center-path[:-1]
    f = np.clip(np.sum(delta*dp, axis=1)/np.sum(dp*dp, axis=1), 0, 1)
    return float(np.min(np.linalg.norm(delta-f[:, None]*dp, axis=1)))


def run(case, gap=None, delay=None, guard=True, evasion_distance=None, command_delay=0,
        late_overlay=False, sectors=False):
    xy, default_gap, default_delay = CASES[case]
    gap = default_gap if gap is None else gap
    delay = default_delay if delay is None else delay
    # Preserve the original 2 m/s matrix for comparison with the earlier trials.
    track = gym.Track(sectors=True) if sectors else gym.Track(speed_cap=2.)
    line = RacingLine(track.points)
    grid = gym.load_grid()
    ctrl = Control(load_vehicle('sim'))
    planner = Planner(track, grid)
    if evasion_distance is not None:
        planner.evasion_distance = evasion_distance
    msg = obstacle(xy, planner.converter)
    obs = msg.obstacles[0]
    planner.obstacles = [obs]
    machine = Selection(track, obs)
    hz = gym.CONTROL_HZ
    period = round(hz/planner.rate_hz)
    collision_radius = (obs.size+ctrl.gym.length)/2
    first = track.points[np.searchsorted(track.s, (obs.s_center-gap-3.) % track.length)]
    env = gym.make_gym()
    env.reset(poses=np.array([[first.x_m, first.y_m, first.psi_rad], [1000., 1000., 0.]]))
    agent = env.unwrapped.sim.agents[0]
    result = dict(case=case, guard=guard, late_overlay=late_overlay, sectors=sectors,
                  detection_gap_m=gap, plan_delay_cycles=delay,
                  evasion_distance_m=planner.evasion_distance,
                  command_delay_cycles=command_delay, overtaking_ttl_s=machine.overtaking_ttl_sec,
                  collision_radius_m=collision_radius, outcome='timeout')
    reasons = Counter()
    modes = Counter()
    closest = np.inf
    stopped = 0
    detected = None
    queue = deque([[0., 0.]]*command_delay)
    try:
        for k in range(12*hz):
            now = Time(nanoseconds=int(1e9*(1+k/hz)))
            msg.header.stamp = now.to_msg()
            z = gym.observe(agent)
            _, _, idx = track.project(z[:2])
            s, d = planner.converter.get_frenet(*z[:2, None]).ravel()
            vs = float(z[3]*np.cos(z[2]-track.points[idx].psi_rad))
            planner.cur_s = machine.cur_s = s
            machine.cur_d = d
            planner.cur_d, planner.cur_yaw = d, z[2]
            planner.cur_vs = machine.cur_vs = vs
            machine.current_position = z[:3]
            machine.time = planner.time = now
            remaining = planner._signed_gap(obs.s_center)
            strategy = track.strategy(idx)
            # The overlay veto sees the virtual obstacle immediately, unlike
            # the delayed tracker. Replay its detection by nominal baseline
            # time if braking has prevented reaching the requested gap.
            if detected is None and (remaining <= gap or (not late_overlay and k >= round(2.04*hz))):
                detected = k
                result.update(first_gap_m=remaining, first_speed_mps=float(z[3]))
            if detected is not None and not machine.merged:
                age = k-detected-delay
                if age >= 0 and age % period == 0:
                    path = planner._plan({})
                    machine.static_avoidance_cb(path)
                machine.select(strategy, obs, remaining, result)
                if machine.committed and 'first_path_distance_m' not in result:
                    path_xy = machine.cur_static_avoidance_wpnts.array[:, :2]
                    result.update(side=machine.static_avoidance_wpnts.ot_side,
                                  first_path_gap_m=remaining,
                                  first_path_distance_m=min_distance(path_xy, xy))
            modes[strategy.state] += 1
            try:
                command = ctrl.run(z, strategy, (s, vs), machine.track_length, grid, line)
                if command['recovering']:
                    check_recovery_obstacles({'static': msg}, now.nanoseconds, ctrl.cfg['strategy_age'],
                                             command['states'], ctrl.times,
                                             ctrl.body_length, ctrl.body_width)
                elif guard and (not late_overlay or detected is not None):
                    check_static_path(msg, now.nanoseconds, ctrl.cfg['strategy_age'],
                                      command['states'], ctrl.times, ctrl.body_length, ctrl.cfg)
                speed, steer = command['speed'], command['steer']
            except (ValueError, RuntimeError, TimeoutError) as exc:
                reasons[str(exc)] += 1
                ctrl.reset(keep_recovery=True)
                speed, steer = 0., 0.
            stopped = stopped+1 if speed == 0 and z[3] < .025 else 0
            if stopped >= hz:
                result['outcome'] = 'stopped'
                break
            if remaining <= -5.:
                result['outcome'] = ('passed' if result.get('merge_mode') == 'GB_TRACK'
                                     and abs(d) < .1 and speed > 0
                                     else 'not_settled')
                break
            queue.append([steer, speed])
            action = np.array([queue.popleft(), [0., 0.]])
            for _ in range((k+1)*gym.GYM_HZ//hz-k*gym.GYM_HZ//hz):
                state, *_ = env.step(action)
                closest = min(closest, float(np.linalg.norm(agent.state[:2]-xy)))
                if state['collisions'][0] or closest < collision_radius:
                    result['outcome'] = 'wall' if state['collisions'][0] else 'collision'
                    break
            if result['outcome'] != 'timeout':
                break
    finally:
        env.close()
    result.update(final_gap_m=remaining, final_offset_m=float(d),
                  min_center_distance_m=closest, clearance_m=closest-collision_radius,
                  modes=modes, zero_reasons=reasons)
    return result


def scenarios(case, matrix, gap, delay, command_delay):
    for name in (CASES if case == 'both' else [case]):
        if not matrix:
            yield name, gap, delay, command_delay
            continue
        for lag in (0, 1, 2):
            for planner_delay in (0, 1, 4, 8):
                yield name, None, planner_delay, lag
            if name == 'late':
                for extra in (1.25, 1.50, 1.70, 1.80, 1.95, 2., 2.10, 2.35):
                    yield name, extra, None, lag


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--case', choices=[*CASES, 'both'], default='both')
    parser.add_argument('--gap', type=float, help='first TRAILING distance in metres')
    parser.add_argument('--delay', type=int, help='control cycles before first planner result')
    parser.add_argument('--command-delay', type=int, choices=range(6),
                        help='additional 20 ms cycles before Gym receives a command')
    parser.add_argument('--matrix', action='store_true', help='sweep planner and command delays and gaps')
    parser.add_argument('--sectors', action='store_true', help='Use test0 sectors without the 2 m/s benchmark cap.')
    parser.add_argument('--late-overlay', action='store_true',
                        help='withhold the obstacle from the veto until the tracker sees it')
    parser.add_argument('--evasion-distance', type=float, help='override planner edge gap in metres')
    parser.add_argument('--no-guard', action='store_true', help='offline baseline only')
    args = parser.parse_args()
    if args.gap is not None and not .5 <= args.gap <= 8.:
        parser.error('gap must be in [0.5, 8] metres')
    if args.delay is not None and args.delay < 0:
        parser.error('delay must be non-negative')
    if args.evasion_distance is not None and not 0 < args.evasion_distance < 2.:
        parser.error('evasion-distance must be in (0, 2) metres')
    if args.matrix and any(x is not None for x in (args.command_delay, args.delay, args.gap)):
        parser.error('the matrix sets both delays and detection gaps')
    with redirect_stdout(sys.stderr):
        results = [run(case, gap, delay, not args.no_guard, args.evasion_distance,
                       lag, args.late_overlay, args.sectors)
                   for case, gap, delay, lag in scenarios(args.case, args.matrix,
                                                          args.gap, args.delay, args.command_delay or 0)]
    print(json.dumps(results, indent=2, allow_nan=False))
    if args.matrix and any(r['outcome'] != 'passed' for r in results):
        sys.exit(1)
