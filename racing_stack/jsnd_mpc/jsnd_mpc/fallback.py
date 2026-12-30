"""Bounded reuse of the last accepted MPCC plan after a solver failure.

Order: recheck and continue the plan, ramp the speed down along the current
path, then give up so that the node commands zero. Ported from the LTV-MPC
(JSND_MPC, mpc-refactor). Only the ROS executor thread uses this object, so it
never touches the Control state that a late worker may still be changing.
"""
from math import atan, cos, hypot, isfinite, sin, tan
from pathlib import Path

import numpy as np
import yaml

from .reference import wrap

# Measured minus planned state, same limits as the LTV-MPC.
CROSS_TOL, ALONG_TOL, YAW_TOL, FASTER_TOL = .10, .30, .15, .50
CAP_TOL = .30        # m/s above a lower path cap that continuation may brake off
LOOKAHEAD = 1.0      # m, soft stop steering
STANDSTILL = .025    # m/s


def load_limits(directory=None):
    directory = Path(directory or Path(__file__).resolve().parents[1]/'config')
    c = yaml.safe_load((directory/'fallback.yaml').read_text())
    if (not isinstance(c, dict) or set(c) != {'continuation_s', 'soft_stop_s', 'soft_stop_decel'}
            or any(type(v) not in (int, float) or not isfinite(v) or v <= 0 for v in c.values())
            or max(c['continuation_s'], c['soft_stop_s']) > .5):
        raise ValueError('invalid MPCC fallback settings')
    return c


class Refused(Exception):
    """The old plan no longer fits the measured state or the current path."""


class Fallback:
    def __init__(self, control, limits):
        self.control = control
        self.limits = limits
        self.ref = control.new_reference()
        self.clear()

    def clear(self):
        self.plan = self.command = None
        self.failed_at = self.soft_at = None

    def accept(self, t, result, overtaking, strategy_state=None):
        """Remember a published solution. t is its state stamp in ns."""
        self.plan = dict(t=t, states=result['states'], inputs=result['inputs'],
                         reference=result['reference'])
        self.strategy_state = strategy_state
        self.recovering, self.overtaking = result['recovering'], overtaking
        self.command = result['speed'], result['steer_target'], result['u']
        self.failed_at = self.soft_at = None

    def step(self, now, t, z, strategy, frenet, length, line, grid, guard):
        """Return a command. ValueError or RuntimeError means a hard stop.

        now is monotonic seconds, t the ns stamp of the measured state z.
        guard(states, intervals, recovering) raises ValueError on an obstacle.
        """
        if self.command is None:
            raise RuntimeError('no accepted plan')
        if self.failed_at is None:
            self.failed_at = now
        # Current path, stop instructions, trailing gap and speed caps.
        self.ref.reset()
        self.ref.recovering = self.recovering
        cap = self.ref.build(strategy, z, self.control.times, self.control.target_max,
                             frenet, length, line)[0, 3]
        refused = 'soft stop active'
        if self.soft_at is None:
            try:
                return self._continue(now, t, z, cap, grid, guard)
            except (Refused, ValueError) as exc:
                refused = str(exc)
                self.plan = None    # only a new solution may end the soft stop
                self.soft_at = now
        return self._soft(now, z, cap, grid, guard, refused)

    def _issue(self, mode, z, u, cap, refused=''):
        speed, steer, target = self.control.issue(
            z, u, cap, self.recovering, self.overtaking, self.command[0], self.command[1])
        if mode == 'soft_stop':
            # Ramp down even if the measured speed does not follow.
            ramp = self.command[0]-self.control.times[0]*self.limits['soft_stop_decel']
            speed = min(speed, ramp, float(z[3]))
        if not (isfinite(speed) and isfinite(steer)) or speed <= STANDSTILL:
            raise RuntimeError('fallback reached standstill')
        self.command = speed, target, u
        return dict(mode=mode, speed=speed, steer=steer, u=u, refused=refused)

    def _continue(self, now, t, z, cap, grid, guard):
        c, times, plan = self.control.cfg, self.control.times, self.plan
        left = self.limits['continuation_s']-(now-self.failed_at)
        age = (t-plan['t'])*1e-9
        # The state stamp can lag by odom_age, a frozen process cannot hide.
        if left <= 0 or not 0 <= age <= self.limits['continuation_s']+c['odom_age']:
            raise Refused('continuation time limit')
        nodes = np.r_[0., np.cumsum(times)]
        i = int(np.searchsorted(nodes, age, 'right'))-1
        states = plan['states']
        expect = states[i]+(age-nodes[i])/times[i]*(states[i+1]-states[i])
        dx, dy = z[:2]-expect[:2]
        co, si = cos(expect[2]), sin(expect[2])
        turn = wrap(z[2]-expect[2])
        if (abs(dy*co-dx*si) > CROSS_TOL or abs(dx*co+dy*si) > ALONG_TOL
                or abs(turn) > YAW_TOL or z[3]-expect[3] > FASTER_TOL):
            raise Refused('measured state left the plan')
        if z[3] > cap+CAP_TOL:
            raise Refused('new lower speed cap')

        # Move the remaining trajectory onto the measured pose and recheck the
        # part needed to finish the continuation and brake, on current data.
        future = np.vstack((expect, states[i+1:]))
        offset = future[:, :2]-expect[:2]
        co, si = cos(turn), sin(turn)
        future[:, :2] = z[:2]+offset@np.array([[co, si], [-si, co]])
        future[:, 2] += turn
        intervals = np.r_[nodes[i+1]-age, times[i+1:]]
        need = z[3]*left+z[3]**2/(2*c['braking'])
        arc = np.r_[0., np.cumsum(np.linalg.norm(np.diff(future[:, :2], axis=0), axis=1))]
        count = min(len(future), int(np.searchsorted(arc, need))+1)
        count = max(count, 2)
        self._map(grid, future[:count])
        guard(future, intervals, self.recovering)
        self._same_path(plan['reference'][i+1:i+count])

        previous = self.command[2]
        u = plan['inputs'][i].copy()
        slew = np.array([c['delta_accel'], c['delta_rate']])
        u = np.clip(u, previous-slew, previous+slew)
        rate = c['overtake_rate'] if self.overtaking else c['rate_max']
        limit = c['steer_max']
        if self.recovering:
            rate, limit = c['recovery_rate'], c['recovery_steer']
        u = np.clip(u, [c['accel_min'], -rate], [c['accel_max'], rate])
        h = times[0]
        delta = float(np.clip(z[6]+h*u[1], -limit, limit))
        speed = max(z[3], z[3]+h*u[0])
        lateral = speed**2*max(abs(tan(z[6])), abs(tan(delta)))/self.control.p.wheelbase
        if hypot(u[0], lateral) > c['friction']*self.control.p.mu*9.81:
            raise Refused('friction limit')
        return self._issue('plan_continuation', z, u, cap)

    def _same_path(self, points):
        xy = self.ref.spatial[:, :2]
        delta = np.diff(xy, axis=0)
        rel = points[:, None, :2]-xy[:-1]
        f = np.clip((rel*delta).sum(axis=2)/(delta*delta).sum(axis=1), 0., 1.)
        shift = np.linalg.norm(rel-f[..., None]*delta, axis=2).min(axis=1)
        if shift.max() > self.control.cfg['recovery_exit']:
            raise Refused('path changed')

    def _map(self, grid, states):
        # Already inside the margin at the track edge: the outline must be clear.
        size, margin = (self.control.body_length, self.control.body_width), 2*self.control.cfg['margin']
        try:
            grid.check(states[:1], size[0]+margin, size[1]+margin)
        except ValueError:
            margin = 0.
        grid.check(states, size[0]+margin, size[1]+margin)

    def _soft(self, now, z, cap, grid, guard, refused):
        c, p, h = self.control.cfg, self.control.p, self.control.times[0]
        left = self.limits['soft_stop_s']-(now-self.soft_at)
        if left <= 0:
            raise RuntimeError(f'soft stop time limit, {refused}')
        # Rear-axle pure pursuit on the current path. Holding the wheel would
        # run wide while the car is still rolling through a corner.
        rear = z[:2]-p.lr*np.array([cos(z[2]), sin(z[2])])
        path = self.ref.spatial
        x, y = (np.interp(LOOKAHEAD-p.lr, path[:, 5], path[:, j]) for j in (0, 1))
        dx, dy = x-rear[0], y-rear[1]
        lateral = dy*cos(z[2])-dx*sin(z[2])
        limit = c['recovery_steer'] if self.recovering else c['steer_max']
        rate = c['recovery_rate'] if self.recovering else c['rate_max']
        target = np.clip(atan(2*p.wheelbase*lateral/max(dx*dx+dy*dy, 1e-6)), -limit, limit)
        u = np.array([-self.limits['soft_stop_decel'], np.clip((target-z[6])/h, -rate, rate)])
        # Recheck the distance covered before a hard stop takes over.
        n = 5
        dt, states = left/n, np.repeat(z[None], n+1, axis=0)
        for i in range(n):
            s = states[i]
            v = max(0., s[3]+dt*u[0])
            states[i+1, 2] = s[2]+dt*s[3]*tan(target)/p.wheelbase
            yaw = .5*(s[2]+states[i+1, 2])
            states[i+1, :2] = s[:2]+.5*dt*(s[3]+v)*np.array([cos(yaw), sin(yaw)])
            states[i+1, 3] = v
        self._map(grid, states)
        guard(states, np.full(n, dt), self.recovering)
        return self._issue('soft_stop', z, u, cap, refused)
