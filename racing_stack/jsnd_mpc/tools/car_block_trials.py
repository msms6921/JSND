#!/usr/bin/env python3
"""An object blocks the avoidance path while the CAR passes another one. No ROS graph.

Reproduces the stops of 2026-12-29: OVERTAKE around box A at 1 m/s, then box B
is seen on that path 2.85 m ahead and the state machine drops to TRAILING until
the planner has a new path. ControllerNode and SimpleMuxNode run unmodified in
virtual time. The state machine, planner and vehicle are simplified models, so
this compares controller logic and does not predict the car.
"""
import argparse
from collections import deque
import copy
import itertools
import json
from multiprocessing import get_context
import runpy
from types import SimpleNamespace as Obj
from unittest.mock import Mock

import numpy as np
from rclpy.clock import ClockType
from rclpy.time import Time

from car_edge_trials import STACK, load, make_node
from jsnd_mpc.model import step

SIZE = .30          # m, both boxes
BESIDE = .57        # m, path to box centre when passing: half its size + evasion_distance
MIN_FREE, WALL = .13, .32    # m, min_free_dist_m and boundary_margin of the static planner
SHIFT = .20         # m, box A stands this far off the racing line, on the other side


def smooth(x):
    x = np.clip(x, 0., 1.)
    return x*x*x*(10-15*x+6*x*x)


class Track:
    """Racing line with lateral offsets, as the planners publish them."""

    def __init__(self, points):
        self.w = points[:-1]
        self.xy = np.array([(p.x_m, p.y_m) for p in self.w])
        self.psi = np.array([p.psi_rad for p in self.w])
        self.s = np.array([p.s_m for p in self.w])
        self.length = points[-1].s_m

    def at(self, s, d):
        i = int(np.abs((self.s-s+self.length/2) % self.length-self.length/2).argmin())
        return self.xy[i]+d*np.array([-np.sin(self.psi[i]), np.cos(self.psi[i])])

    def locate(self, z):
        i = int(np.linalg.norm(self.xy-z[:2], axis=1).argmin())
        dx, dy = z[:2]-self.xy[i]
        return i, self.s[i]+dx*np.cos(self.psi[i])+dy*np.sin(self.psi[i]), dy*np.cos(self.psi[i])-dx*np.sin(self.psi[i])

    def fits(self, offset, s):
        """Boundary margin of the static planner along the whole manoeuvre."""
        k = np.flatnonzero(np.abs((self.s-s+self.length/2) % self.length-self.length/2) < 3.)
        d = offset(self.s[k])
        left, right = (np.array([getattr(self.w[j], name) for j in k]) for name in ('d_left', 'd_right'))
        moved = np.abs(d) > .02
        return bool(np.all((left-d >= WALL)[moved & (d > 0)]) and np.all((right+d >= WALL)[moved & (d < 0)]))

    def path(self, i, offset, count, speed):
        k = (i+np.arange(count+2)) % len(self.w)
        d = offset(self.s[k])
        xy = self.xy[k]+d[:, None]*np.stack([-np.sin(self.psi[k]), np.cos(self.psi[k])], axis=1)
        step_ = np.diff(xy, axis=0)
        psi = np.unwrap(np.arctan2(step_[:, 1], step_[:, 0]))
        kappa = np.convolve(np.gradient(psi)/np.linalg.norm(step_, axis=1), np.ones(3)/3, 'same')
        return [Obj(x_m=xy[j, 0], y_m=xy[j, 1], psi_rad=psi[j], s_m=self.s[k[j]], kappa_radpm=kappa[j],
                    vx_mps=speed, ax_mps2=.5, d_left=0., d_right=0.) for j in range(count)]


def make_mux(clock, wait, steer_max):
    cls = runpy.run_path(str(STACK/'scripts/simple_mux_node.py'))['SimpleMuxNode']
    mux = object.__new__(cls)
    mux.get_clock = lambda: Obj(now=lambda: Time(nanoseconds=clock.ns(), clock_type=ClockType.ROS_TIME))
    mux.get_logger = Mock()
    mux.hardware_mpcc, mux.estop, mux.current_host = True, None, 'idle'
    mux.auto_max_speed, mux.max_steer, mux.joy_freshness_threshold = 8., .4, 1.
    mux.auto_max_steer = steer_max
    mux.released, mux.moved, mux.wait_since, mux.human_drive, mux.autodrive = True, False, None, None, None
    mux.wait_frame, mux.obstacle_wait_s = 'obstacle_wait' if wait else None, 10.
    mux.drive_pub = Mock()
    return mux


def gap_to_box(z, p, box):
    """Free distance from the car outline to a square box, taken as a disc."""
    c, s = np.cos(z[2]), np.sin(z[2])
    dx, dy = box-z[:2]
    x, y = abs(dx*c+dy*s)-p.envelope_length/2, abs(dy*c-dx*s)-p.width/2
    return np.hypot(max(x, 0.), max(y, 0.))-SIZE/2 if max(x, y) > 0 else -SIZE/2


def trial(job):
    a = Obj(**dict(dict(over={}, edge_speed=None, speed=1.2, seconds=25., trace=False, late=None, run=3.5), **job))
    points, grid = load(a.map)
    track, rng, clock = Track(points), np.random.default_rng(a.seed), Obj(t=100.)
    clock.ns = lambda: round(clock.t*1e9)
    n, pair = make_node(Obj(**dict(vars(a), new=True)), points, grid, clock)
    mux = make_mux(clock, a.new, n.c['steer_max'])
    if not a.new:
        n.hold.remember = lambda *_: None
        n.may_wait = lambda *_: False
    n.track = track
    n.events, p = Mock(), n.p
    out = []
    n.drive = Obj(publish=mux._drive_cb)
    mux.drive_pub.publish = lambda m: (out.append(m), setattr(n, 'mux', copy.deepcopy(m)))

    s_a = (track.s[a.start]+a.run) % track.length
    ahead = lambda s, ref: (s-ref+track.length/2) % track.length-track.length/2
    w = track.w[a.start]
    side = 1. if track_room(track, s_a, 1) > track_room(track, s_a, -1) else -1.
    s_b = s_a+a.behind
    beside = lambda s: side*(BESIDE-SHIFT)*smooth((ahead(s, s_a)+2.6)/2.2)*(1-smooth((ahead(s, s_a)-.4)/2.))
    # The new path returns to the line sooner, between the boxes.
    sooner = lambda s: side*(BESIDE-SHIFT)*smooth((ahead(s, s_a)+2.6)/2.2)*(1-smooth((ahead(s, s_a)-.1)/1.4))
    if not track.fits(beside, s_a) or not track.fits(sooner, s_a):
        return dict(job, skipped=True)      # the static planner would refuse these paths
    box_a = track.at(s_a, -side*SHIFT)
    d_b = side*a.lateral
    box_b = track.at(s_b, d_b)

    z = np.array([w.x_m, w.y_m, w.psi_rad, 0., 0., 0., 0.])
    line, past, noise = deque([0.]*200, maxlen=200), [], np.zeros(3)
    cmd, clear, seen_at, new_path, still, stops, trace = (0., 0.), [9., 9.], None, None, 0., 0, []
    done = first_stop = resumed = reason = None
    rolling, least, decel, before, held = False, 9., 0., 0., 0
    ticks = strategy_at = 0
    contact = frozen = late_at = None
    beside_full = side*(BESIDE-SHIFT)
    for ms in range(int(a.seconds*1000)):
        clock.t = 100.+ms*.001
        if ms % 5 == 0:
            line.append(cmd[1])
            u = np.array([np.clip((cmd[0]-z[3])/.25, -5., 2.),
                          np.clip((line[-1-int(a.delay/.005)]-z[6])/.005, -p.rate_max, p.rate_max)])
            z = step(z, u, .005, p)
            z[3] = max(0., z[3])
            if z[3] > .3:
                rolling = True
            if rolling and z[3] < .03:
                stops, rolling = stops+1, False
                first_stop = first_stop or ms
            if stops and rolling and resumed is None:
                resumed = ms
            for k, box in enumerate((box_a, box_b)):
                if k == 0 or seen_at is not None and not (a.ghost and new_path):
                    clear[k] = min(clear[k], gap_to_box(z, p, box))
            if min(clear) <= 0:
                contact = 'box'
                break
            try:
                grid.check(z[None], p.envelope_length, p.width)
            except ValueError:
                contact = 'wall'
                break
        i, s, d = track.locate(z)
        if ahead(s, s_b) > 1.5 and done is None:
            done = ms/1000
            break
        if ms % 10 == 0:
            noise = .9*noise+np.sqrt(1-.81)*rng.normal(0., a.noise, 3)
            pair.echoes.append((clock.ns(), float(cmd[1])))
            seen = z.copy()
            seen[:3] += noise
            seen[6] = cmd[1]
            n.pair.latest = clock.ns(), seen
        if ms % 50 == 0:        # tracking, 20 Hz
            if seen_at is None and ahead(s_b, s) < a.seen:
                seen_at = ms
            stamp = Time(nanoseconds=clock.ns()).to_msg()
            boxes = [box_a] if ahead(s_a, s) > -1.5 else []
            if seen_at is not None:
                new_path = ms-seen_at >= a.replan*1000
                if not (a.ghost and new_path):
                    boxes.append(box_b)
            if a.dropout and stops and ms % 1000 < 150:
                boxes = []
            jitter = lambda: rng.normal(0., .01, 2)
            tracked = [Obj(x_m=b[0]+e[0], y_m=b[1]+e[1], size=SIZE, is_static=True, is_visible=True, vs=0.,
                           s_center=float(track.locate(b)[1] % track.length)) for b in boxes for e in (jitter(),)]
            n.tracked = Obj(header=Obj(stamp=stamp, frame_id='map'), obstacles=tracked)
        if ms >= strategy_at:   # state machine, 40 Hz
            strategy_at += 25
            stamp = Time(nanoseconds=clock.ns()).to_msg()
            header = Obj(stamp=stamp, frame_id='map')
            n.frenet = Obj(header=header, pose=Obj(pose=Obj(position=Obj(x=float(s)))),
                           twist=Obj(twist=Obj(linear=Obj(x=float(z[3])))))
            if a.late and late_at is None and ahead(s_a, s) < a.late:
                late_at = ms        # a corner hid the box until now
                late_path = lambda q, d=d, s=s, n=ahead(s_a, s)-.2: (
                    d*(1-smooth(ahead(q, s)/n))+beside_full*smooth(ahead(q, s)/n))*(1-smooth((ahead(q, s_a)-.4)/2.))
            if a.late and late_at is None:
                tracked = []
            near = [o for o in tracked if -SIZE/2 < ahead(o.s_center, s) < 9.]
            nearest = lambda: min(near, key=lambda o: (ahead(o.s_center, s) < 0, ahead(o.s_center, s)))
            # Planned from the present offset, as the static planner does.
            again = lambda q, d=d, s=s: sooner(q)+(d-sooner(np.array([s]))[0])*(1-smooth(ahead(q, s)/1.0))

            def free_path():
                """The planner and state machine accept only a path that clears both boxes."""
                q = np.array([(w.x_m, w.y_m) for w in track.path(i, again, 40, 1.2)])
                return all(np.linalg.norm(q-b, axis=1).min()-SIZE/2-p.width/2 >= MIN_FREE
                           for b in (box_a, box_b) if ahead(track.locate(b)[1], s) > 0.)
            if near:
                frozen = None      # a new RECOVERY starts a new path
            if not near:
                msg = Obj(state='GB_TRACK' if abs(d) < .1 else 'RECOVERY', targets=[])
                if abs(d) < .1:
                    frozen = None
                    offset = lambda q: 0.*q
                else:
                    if frozen is None:
                        frozen = lambda q, d=d, s=s: d*(1-smooth(ahead(q, s)/2.5))
                    offset = frozen
            elif a.late and (ms-late_at < a.replan*1000):
                msg = Obj(state='TRAILING', targets=[nearest()])
                offset = lambda q: 0.*q
            elif a.late:
                msg, offset = Obj(state='OVERTAKE', targets=[]), late_path
            elif seen_at is not None and not (new_path and (a.ghost or free_path())):
                msg = Obj(state='TRAILING', targets=[nearest()])
                offset = lambda q: 0.*q
                if abs(d) > .05:
                    offset = lambda q, d=d, s=s: d*(1-smooth(ahead(q, s)/2.5))
            else:
                msg = Obj(state='OVERTAKE', targets=[])
                offset = beside
                if new_path and not a.ghost:
                    offset = again
            n.behavior(Obj(header=header, state=msg.state, trailing_targets=msg.targets,
                           local_wpnts=track.path(i, offset, 60, max(1.2, a.speed))))
            held += n.held
        if ms >= ticks:
            ticks += 25
            n.tick()
        elif ms % 2 == 0:
            n.poll()
        if ms % 20 == 0:
            if ms == 200:
                mux.current_host = 'autodrive'      # RB
            mux.pad = Obj(header=Obj(stamp=Time(nanoseconds=clock.ns()).to_msg()))
            mux._is_fresh = lambda m, f=type(mux)._is_fresh: m is mux.pad or f(mux, m)
            mux._loop()
            m = out[-1].drive
            cmd = m.speed, m.steering_angle
            if a.trace:
                trace.append((ms, round(float(s-s_a), 2), round(float(d), 2), round(float(z[3]), 2), round(m.speed, 2),
                              n.strategy.state, n.held, mux.current_host, n.last_reason))
            if ms > 200 and mux.current_host == 'idle':
                reason = reason or n.last_reason or 'zero command'
                still += .02
                if still > 1.:
                    break
    if seen_at is None and a.seen > 0:
        return dict(job, skipped=True)      # the setup itself cannot be driven here
    armed = mux.current_host == 'autodrive'
    result = ('contact '+contact if contact else 'passed' if done and not stops else 'passed after a stop' if done
              else 'needs RB' if not armed else 'still waiting')
    return dict(job, result=result, t=done, stops=stops, held=held, min_a=round(clear[0], 3), min_b=round(clear[1], 3),
                pause=(resumed-first_stop)/1000 if resumed else None, reason=reason, trace=trace)


def track_room(track, s, side):
    i = int(np.abs(track.s-s % track.length).argmin())
    return track.w[i].d_left if side > 0 else track.w[i].d_right


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--maps', nargs='+', default=['12_29_3', '12_29_2'])
    parser.add_argument('--workers', type=int, default=6)
    parser.add_argument('--starts', type=int, default=12)
    args = parser.parse_args()
    jobs = []
    for name in args.maps:
        count = len(load(name)[0])-1
        for new, replan, start, seed in itertools.product(
                (False, True), (.3, .6, .9, 2., 99.), range(0, count, max(1, count//args.starts)), (0, 1)):
            jobs.append(dict(map=name, new=new, replan=replan, start=start, seed=seed, ghost=False, dropout=replan == 99.,
                             behind=1.6, lateral=.45, seen=2.85, delay=(.05, .12)[seed], noise=(.0, .01)[seed]))
            if replan < 1.:
                jobs.append(dict(jobs[-1], ghost=True))
    with get_context('spawn').Pool(args.workers) as pool:
        rows = [r for r in pool.map(trial, jobs, chunksize=2) if not r.get('skipped')]
    keys = 'map', 'new', 'ghost', 'replan'
    for key in dict.fromkeys(tuple(r[k] for k in keys) for r in sorted(rows, key=lambda r: [r[k] for k in keys])):
        g = [r for r in rows if tuple(r[k] for k in keys) == key]
        results = [r['result'] for r in g]
        print(json.dumps(dict(zip(keys, key), runs=len(g), **{k: results.count(k) for k in sorted(set(results))},
                              min_gap_a=min(r['min_a'] for r in g), min_gap_b=min(r['min_b'] for r in g),
                              why=sorted({r['reason'] for r in g if r['result'] not in ('passed', 'passed after a stop')
                                          and r['reason']})[:3])))


if __name__ == '__main__':
    main()
