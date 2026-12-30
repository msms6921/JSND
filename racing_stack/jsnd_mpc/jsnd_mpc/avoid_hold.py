"""Keep following the last path, slowing down, while it is blocked. No ROS imports.

The state machine drops OVERTAKE as soon as another object touches the path,
and the trailing gap to the object being passed then commands an instant stop,
although the planner usually finds a new path within a second. The old path is
checked here against the tracked objects, and gets a speed profile that ends
before the first one in the way:  v(d) = sqrt(2 * a * d).

The racing line is held the same way: a box behind a corner is first seen less
than 2 m ahead, and TRAILING would stop the car before the planner has a path.
There a is chosen once, so that the speed falls from its present value instead
of jumping down. It never exceeds braking. An avoidance path uses blocked_decel.
"""
from copy import copy

import numpy as np

LATERAL = .30       # m, the car has left the path
MOVING = 1.0        # m, a moving object this close to the path ends the hold
REACTION = .10      # s, travelled before braking starts
MIN_SPEED = .30     # m/s, stop here instead of crawling: the motor stalls below


class AvoidHold:
    def __init__(self, cfg, width):
        self.cfg, self.half = cfg, .5*width
        self.clear()

    def clear(self):
        self.path = self.since = self.decel = None
        self.line = False       # the path is the racing line, not an avoidance path

    def remember(self, strategy):
        """Store a path that the car is really driving."""
        self.path, self.since, self.decel = strategy.local_wpnts, None, None
        self.line = strategy.state == 'GB_TRACK'

    def apply(self, now, z, strategy, obstacles):
        """Return an OVERTAKE strategy on the old path, or None to stop as before.

        now is monotonic seconds. The caller guarantees fresh inputs.
        """
        if self.path is None:
            return None
        held = None
        if strategy.trailing_targets and all(o.is_static for o in strategy.trailing_targets):
            self.since = now if self.since is None else self.since
            if now-self.since <= self.cfg['blocked_hold_s']:
                held = self._slow(z, strategy, obstacles)
        if held is None:
            self.clear()    # only another driven path may start another hold
        return held

    def _slow(self, z, strategy, obstacles):
        c = self.cfg
        xy = np.array([(w.x_m, w.y_m) for w in self.path])
        if len(xy) < 2 or not np.isfinite(xy).all():
            return None
        step = np.diff(xy, axis=0)
        arc = np.r_[0., np.cumsum(np.hypot(*step.T))]
        size2 = np.maximum((step**2).sum(axis=1), 1e-12)
        f = np.clip(((z[:2]-xy[:-1])*step).sum(axis=1)/size2, 0., 1.)
        off = np.linalg.norm(xy[:-1]+f[:, None]*step-z[:2], axis=1)
        i = int(off.argmin())
        if off[i] > LATERAL:
            return None
        here = arc[i]+f[i]*(arc[i+1]-arc[i])

        side, end = self.half+c['blocked_width'], np.inf
        for o in obstacles:
            if not np.isfinite([o.x_m, o.y_m, o.size]).all() or o.size < 0:
                return None
            ahead = np.hypot(*(xy[i:]-[o.x_m, o.y_m]).T)-.5*o.size
            if not o.is_static:
                if ahead.min() < MOVING:
                    return None
                continue
            hit = np.flatnonzero(ahead < side)
            if hit.size:
                # blocked_gap is from the car's centre to the near edge.
                # The point before the first hit, or the path spacing eats the gap.
                end = min(end, arc[i+max(0, hit[0]-1)]+side-c['blocked_gap'])
        left, v = end-here, max(0., z[3])
        # Once braking on the racing line, small lags must not turn it into a stop.
        if self.decel is None and left < REACTION*v+v*v/(2*c['braking']):
            return None     # too close to slow down gently
        decel = self.decel or c['blocked_decel']
        if self.line and self.decel is None and np.isfinite(end):
            decel = self.decel = max(decel, v*v/(2*(left-REACTION*v)) if v else 0.)
        if 2*decel*left < MIN_SPEED**2:
            return None     # close enough, stop here
        out = copy(strategy)
        out.state, out.trailing_targets, out.local_wpnts = 'OVERTAKE', [], list(self.path)
        if np.isfinite(end):
            limit = np.sqrt(2*decel*np.maximum(0., end-arc))
            for k in np.flatnonzero(limit < [w.vx_mps for w in self.path]):
                w = out.local_wpnts[k] = copy(self.path[k])
                w.vx_mps = float(limit[k])
        return out
