#!/usr/bin/env python3
"""Drive the CAR branch of ControllerNode around a map in virtual time. No ROS graph.

The plant is the nominal vehicle model with an assumed 0.25 s speed lag plus a
steering dead time that the MPC does not know. Pose noise, solver faults and
starts near a wall are injected. One zero command disarms autonomy as on the
car. This is a comparison of controller logic, not a prediction of the vehicle.
"""
import argparse
from collections import Counter, deque
from concurrent.futures import Future
import copy
import json
from multiprocessing import get_context
from pathlib import Path
from types import SimpleNamespace as Obj
from unittest.mock import Mock

import numpy as np
from PIL import Image
from rclpy.time import Time
import yaml

import jsnd_mpc.control as control_module
import jsnd_mpc.node as node_module
import jsnd_mpc.safety as safety
from jsnd_mpc.avoid_hold import AvoidHold
from jsnd_mpc.control import Control
from jsnd_mpc.hardware import HardwareState
from jsnd_mpc.fallback import Fallback, load_limits
from jsnd_mpc.model import step
from jsnd_mpc.recovery_map import RecoveryMap
from jsnd_mpc.reference import RacingLine
from jsnd_mpc.telemetry import DriveSummary
from jsnd_mpc.vehicle import load_vehicle

STACK = Path(__file__).resolve().parents[2]/'stack_master'
ERRORS = dict(infeasible=(.005, 'acados SQP_RTI status 4 pass 1'), timeout=(.021, 'solver timeout'))


class Pool:
    def __init__(self, clock):
        self.clock, self.fault = clock, None

    def submit(self, function, *args):
        future, ready = Future(), self.clock.t+.003
        if self.fault:
            delay, text = ERRORS[self.fault]
            ready = self.clock.t+delay
            future.set_exception(RuntimeError(text))
        else:
            try:
                future.set_result(function(*args))
            except Exception as exc:
                future.set_exception(exc)
        future.done = lambda: self.clock.t >= ready
        return future


def load(name):
    folder = STACK/'maps'/name
    meta = yaml.safe_load((folder/f'{name}.yaml').read_text())
    with Image.open(folder/meta['image']) as image:
        shade = np.flipud(np.asarray(image.convert('L'), dtype=float))
    # Same trinary rule as map_server: only known free cells may be crossed.
    grid = RecoveryMap(np.array(meta['origin'][:2]), meta['resolution'], (255-shade)/255 > meta['free_thresh'])
    wpnts = json.loads((folder/'global_waypoints.json').read_text())['global_traj_wpnts_iqp']['wpnts']
    return [Obj(**w) for w in wpnts], grid


def start_pose(points, w, offset, heading):
    side = 1 if w.d_left < w.d_right else -1       # towards the nearer wall
    return np.array([w.x_m-side*offset*np.sin(w.psi_rad), w.y_m+side*offset*np.cos(w.psi_rad),
                     w.psi_rad+side*heading, 0., 0., 0., 0.])


def clear_start(job, points, grid, p):
    try:
        grid.check(start_pose(points, points[job['start']], job['offset'], job['heading'])[None], p.envelope_length, p.width)
    except ValueError:
        return False
    return True


def tuned(p, over):
    """Control with controller.yaml entries replaced, without touching the file."""
    if not over:
        return Control(p, hardware=True)
    original = control_module.settings
    control_module.settings = lambda *args: dict(original(*args), **over)
    try:
        return Control(p, hardware=True)
    finally:
        control_module.settings = original


def make_node(a, points, grid, clock):
    """The CAR ControllerNode without ROS, in virtual time."""
    # A retry passes its deadline to the solver, so that needs the same clock.
    node_module.monotonic = safety.monotonic = control_module.monotonic = lambda: clock.t
    n = object.__new__(node_module.ControllerNode)
    n.sim, n.p = False, load_vehicle('jsnd_car')
    n.control = tuned(n.p, a.over)
    c = n.c = n.control.cfg
    delay_s = a.over.get('steer_delay', c['steer_delay'])
    n.control.edge_return = a.new
    n.control.target_max = a.speed
    if a.edge_speed:
        c['edge_speed'] = a.edge_speed
    n.job = safety.Deadline(c['timeout_ms']/1000)
    c['timeout_ms'] = 1000   # only the virtual watchdog decides, not the load of this PC
    n.fallback = Fallback(n.control, load_limits())
    if not a.new:
        n.fallback.accept = lambda *_: None
    n.resume, n.served = None, False
    n.hold, n.held, n.waiting = AvoidHold(c, n.p.width), False, False
    n.clear_since = n.tracked = None
    n.get_clock = lambda: Obj(now=lambda: Time(nanoseconds=clock.ns()))
    for name in ('get_logger', 'info', 'pred', 'plan', 'markers', 'body', 'residuals', 'ready', '_context'):
        setattr(n, name, Mock())
    n.markers.get_subscription_count.return_value = 0
    pair = HardwareState(n.p, dict(steering_angle_to_servo_gain=1., steering_angle_to_servo_offset=.5), 1., delay_s)
    n.pair = Obj(latest=None, clear=Mock(), check=lambda now: None, ahead=pair.ahead)
    n.summary, n.obstacles, n.sent, n.plans = DriveSummary(), {}, deque(maxlen=12), deque(maxlen=3)
    n.mux = n.frenet = n.last_reason = n.strategy = n.pending_plan = n.retry_reason = None
    n.recovering = n.need_reset = n.new_pose = False
    n.last_view = float('inf')
    n.line, n.length, n.recovery_map, n.pool = RacingLine(points), points[-1].s_m, grid, Pool(clock)
    return n, pair


def trial(job):
    a = Obj(**dict(dict(over={}, lag=0., age=0., gain=1., flip=None, every=1, trace=False), **job))
    points, grid = load(a.map)
    rng = np.random.default_rng(a.seed)
    clock = Obj(t=100.)
    clock.ns = lambda: round(clock.t*1e9)
    n, pair = make_node(a, points, grid, clock)
    c = n.c
    sent = []
    n.drive = Obj(publish=lambda m: sent.append(m))

    xy = np.array([[w.x_m, w.y_m] for w in points])
    closed = len(points)-1 if np.linalg.norm(xy[0]-xy[-1]) < 1e-5 else len(points)
    w = points[a.start]
    z = start_pose(points, w, a.offset, a.heading)
    z[3], z[6] = a.v0, np.arctan(n.p.wheelbase*w.kappa_radpm)
    line = deque([(0., z[6])]*200, maxlen=200)
    cmd, progress, last, worst, armed, contact = (a.v0, z[6]), 0., None, 0., True, False
    noise, modes, reasons, laps, speeds, off, turn = np.zeros(3), Counter(), Counter(), [], [], [], 0.
    returned, past, straight, commands = None, [], [0., 0.], []
    dt, tick = .005, 0.
    strategy_at = 0
    for ms in range(0, int(a.seconds*1000)):
        clock.t = 100.+ms*.001
        if ms % 5 == 0:
            line.append((ms, cmd[1]))
            steer = a.gain*line[-1-int(a.delay/dt)][1]
            if a.lag:
                steer = z[6]+(steer-z[6])*dt/a.lag
            u = np.array([np.clip((cmd[0]-z[3])/.25, -5., 2.),
                          np.clip((steer-z[6])/dt, -n.p.rate_max, n.p.rate_max)])
            turn += abs(u[1])*dt
            if last is not None and abs(points[last].kappa_radpm) < .12:
                straight[0] += abs(u[1])*dt
                straight[1] += dt
            z = step(z, u, dt, n.p)
            z[3] = max(0., z[3])
            try:
                grid.check(z[None], n.p.envelope_length, n.p.width)
            except ValueError:
                contact = True
                break
            d = np.linalg.norm(xy[:closed]-z[:2], axis=1)
            i = int(d.argmin())
            q = points[i]
            e = abs((z[1]-q.y_m)*np.cos(q.psi_rad)-(z[0]-q.x_m)*np.sin(q.psi_rad))
            off.append(e)
            speeds.append(z[3])
            if last is not None:
                progress += (i-last+closed/2) % closed-closed/2
                if progress >= closed*(len(laps)+1):
                    laps.append(ms/1000)
            last = i
            if returned is None and e < .05 and ms > 100:
                returned = ms/1000
        if ms % 10 == 0:
            # Correlated localization error, and the servo command as wheel angle.
            noise = .9*noise+np.sqrt(1-.81)*rng.normal(0., [a.noise, a.noise, a.noise])
            pair.echoes.append((clock.ns(), float(np.clip(cmd[1], -n.p.steer_max, n.p.steer_max))))
            past.append(z.copy())
            seen = past[max(0, len(past)-1-round(a.age/.01))].copy()
            seen[:3] += noise
            seen[6] = np.clip(cmd[1], -n.p.steer_max, n.p.steer_max)
            n.pair.latest = clock.ns(), seen
        if ms >= strategy_at:
            strategy_at += 50
            i = int(np.linalg.norm(xy[:closed]-z[:2], axis=1).argmin())
            pts = [points[(i+k) % closed] for k in range(60)]
            state = 'GB_TRACK'
            if a.flip and ms > 0:
                # The planner changes its mind while a solve is running.
                strategy_at = ms-ms % 50+52
                odd = ms//50//a.every % 2
                if a.flip == 'state':
                    state = 'OVERTAKE' if odd else 'GB_TRACK'
                elif a.flip == 'path':
                    state, side = 'OVERTAKE', .06 if odd else -.06
                    pts = [Obj(**dict(vars(w), x_m=w.x_m-side*np.sin(w.psi_rad),
                                      y_m=w.y_m+side*np.cos(w.psi_rad))) for w in pts]
                elif odd:
                    pts = [Obj(**dict(vars(w), vx_mps=.8)) for w in pts]
            n.strategy = Obj(state=state, local_wpnts=pts, trailing_targets=[],
                             header=Obj(stamp=Time(nanoseconds=clock.ns()).to_msg(), frame_id='map'))
        n.pool.fault = a.fault if a.fault and ms/1000 % 2. > 2.-a.burst else None
        count = len(sent)
        if ms >= tick:
            tick += 1000/c['hz']
            n.tick()
        elif ms % 2 == 0:
            n.poll()
        for m in sent[count:]:
            if n.last_reason:
                reasons[n.last_reason] += 1
                armed = False
                break
            modes['bridge' if n.fallback.failed_at else 'drive'] += 1
            n.mux = copy.deepcopy(m)
            cmd = m.drive.speed, m.drive.steering_angle
            commands.append((ms, m.drive.speed, float(z[3])))
        if not armed:
            break
    report = n.summary.take()
    return dict(job, contact=contact, stopped=not armed, reason=next(iter(reasons), None), t=ms/1000,
                laps=len(laps), lap=float(np.mean(np.diff(laps))) if len(laps) > 1 else None,
                off_rms=float(np.sqrt(np.mean(np.square(off or [0.])))), off_max=max(off, default=0.), speed=float(np.mean(speeds or [0.])),
                turn=turn/(ms/1000+1e-9), straight=straight[0]/(straight[1]+1e-9), edge=report['edge_commands'], bridge=modes['bridge'], returned=returned,
                replans=sum(report['replanned_for'].values()), trace=commands if a.trace else None)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('suite', choices=['edge', 'laps', 'faults', 'speeds'])
    parser.add_argument('--map', default='12_29_3')
    parser.add_argument('--workers', type=int, default=6)
    args = parser.parse_args()
    base = dict(map=args.map, seed=0, new=True, speed=1.2, edge_speed=None, start=0, offset=0., heading=0.,
                v0=1.1, delay=0., noise=0., fault=None, burst=0., seconds=30.)
    old_new, jobs = (False, True), []
    if args.suite in ('edge', 'speeds'):
        values = (None,) if args.suite == 'edge' else (.55, .7, .85, 1., 1.15)
        for new in old_new if args.suite == 'edge' else (True,):
            for es in values:
                for start in range(0, 212, 15):
                    for offset, heading in ((.15, 0.), (.18, .1), (.20, 0.), (.22, .1), (.25, 0.)):
                        jobs.append(dict(base, new=new, edge_speed=es, start=start, offset=offset,
                                         heading=heading, seconds=5., delay=.05))
        keys = ('new', 'edge_speed', 'offset', 'heading') if args.suite == 'edge' else ('edge_speed',)
    elif args.suite == 'laps':
        for new in old_new:
            for delay in (0., .05, .1, .15):
                for noise in (0., .02):
                    jobs += [dict(base, new=new, delay=delay, noise=noise, seed=s, start=30*s,
                                  seconds=40.) for s in range(4)]
        keys = 'new', 'delay', 'noise'
    else:
        for new in old_new:
            for fault in ERRORS:
                for burst in (.03, .1, .2, .3, .6):
                    jobs += [dict(base, new=new, fault=fault, burst=burst, delay=.05, seed=s, start=50*s,
                                  seconds=20.) for s in range(3)]
        keys = 'new', 'fault', 'burst'
    points, grid = load(args.map)
    p, total = load_vehicle('jsnd_car'), len(jobs)
    jobs = [j for j in jobs if clear_start(j, points, grid, p)]
    print(json.dumps(dict(trials=len(jobs), skipped_starts_touching_wall=total-len(jobs))))
    with get_context('spawn').Pool(args.workers) as pool:
        rows = pool.map(trial, jobs, chunksize=2)
    groups = {}
    for r in rows:
        groups.setdefault(tuple(r[k] for k in keys), []).append(r)

    def mean(r, k):
        v = [x[k] for x in r if x[k] is not None]
        return round(float(np.mean(v)), 3) if v else None
    for key, r in groups.items():
        print(json.dumps(dict(zip(keys, key), runs=len(r), stopped=sum(x['stopped'] for x in r),
                              contact=sum(x['contact'] for x in r), lap=mean(r, 'lap'), v=mean(r, 'speed'),
                              rms=mean(r, 'off_rms'), max=round(max(x['off_max'] for x in r), 3),
                              turn=mean(r, 'turn'), back_s=mean(r, 'returned'), edge=sum(x['edge'] for x in r),
                              bridge=sum(x['bridge'] for x in r),
                              why=dict(Counter(x['reason'] for x in r if x['reason']).most_common(3)))))


if __name__ == '__main__':
    main()
