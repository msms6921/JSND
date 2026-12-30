"""Spatial MPCC path and speed envelope from the racing line and strategy. No ROS imports."""

from math import cos, sin, sqrt
import numpy as np


def wrap(angle):
    """Radians in [-pi, pi)."""
    return (angle + np.pi) % (2 * np.pi) - np.pi


class ObstacleStop(ValueError):
    """A standing object is too close ahead. All inputs are fine."""


class PathStop(ValueError):
    """The path itself asks for a stop, or ends here."""


def _path(waypoints):
    if len(waypoints) < 2:
        raise ValueError("missing local path")
    data = np.array([(w.x_m, w.y_m, w.psi_rad, w.vx_mps, w.kappa_radpm, w.s_m,
                      w.d_left, w.d_right, w.ax_mps2) for w in waypoints], dtype=float)
    if not np.all(np.isfinite(data)):
        raise ValueError("nonfinite waypoint")
    if np.any(data[:, 3] < 0):
        raise ValueError("reverse waypoint")

    # The global line and a planner spline can have the same join point.
    # Never discard a stop instruction while coalescing such duplicates.
    steps = np.linalg.norm(np.diff(data[:, :2], axis=0), axis=1)
    if np.any(steps < 1e-6):
        keep = np.r_[0, 1 + np.flatnonzero(steps >= 1e-6)]
        data[keep, 3] = np.minimum.reduceat(data[:, 3], keep)
        data[keep, 8] = np.minimum.reduceat(data[:, 8], keep)
        data = data[keep]
    if len(data) < 2:
        raise ValueError("degenerate local path")
    return data


class RacingLine:
    """Scaled IQP in map coordinates, no duplicated point at the lap seam."""

    def __init__(self, waypoints):
        data = _path(waypoints)
        if np.linalg.norm(data[0, :2]-data[-1, :2]) < 1.e-5:
            data[0, 3] = min(data[0, 3], data[-1, 3])
            data = data[:-1]
        delta = np.roll(data[:, :2], -1, axis=0)-data[:, :2]
        steps = np.linalg.norm(delta, axis=1)
        if (len(data) < 4 or min(steps) < 1.e-6 or max(steps) > 1.
                or np.any(data[:, 6:8] <= 0)
                or np.any(np.cos(data[:, 2]-np.arctan2(delta[:, 1], delta[:, 0])) < .7)):
            raise ValueError("invalid closed racing line or boundaries")
        self.data = data
        self.length = float(sum(steps))

    def path(self, local, mode):
        # A displaced planner spline can have zero/placeholder d_left and d_right.
        # Translate the global corridor to the spline and check the swept body
        # against the actual occupancy grid after nonlinear integration.
        line = self.data
        if mode != 'GB_TRACK':
            dx = local[:, None, 0]-line[:, 0]
            dy = local[:, None, 1]-line[:, 1]
            near = line[np.argmin(dx*dx+dy*dy, axis=1)]
            offset = ((local[:, 1]-near[:, 1])*np.cos(near[:, 2])
                      -(local[:, 0]-near[:, 0])*np.sin(near[:, 2]))
            local[:, 6] = near[:, 6]-offset
            local[:, 7] = near[:, 7]+offset
            return local
        i = np.argmin(np.linalg.norm(line[:, :2]-local[0, :2], axis=1))
        # Keep a few points behind the vehicle to project across a lap seam.
        window = line[(i+np.arange(-3, len(line)-3)) % len(line)]
        count = len(local)
        if count > len(window)-3 or np.max(np.linalg.norm(
                window[3:3+count, :2]-local[:, :2], axis=1)) > .05:
            raise ValueError("local strategy does not match racing line")
        # Never erase an explicit local stop or sector speed reduction.
        window[3:3+count, 3] = np.minimum(window[3:3+count, 3], local[:, 3])
        window[:3, 3] = np.minimum(window[:3, 3], local[0, 3])
        return window


def trailing_cap(targets, frenet, length, speed):
    if not targets or frenet is None or length is None:
        raise ValueError("missing trailing target or Frenet data")
    s, vs = frenet
    if not np.all(np.isfinite([s, vs, length])) or length <= 1:
        raise ValueError("invalid Frenet data")
    cap = float('inf')
    for target in targets:
        if not target.is_visible or not np.all(np.isfinite([target.vs, target.s_center])):
            raise ValueError("trailing target lost")
        gap = (target.s_center - s) % length
        if gap <= 0.5 and target.is_static:
            raise ObstacleStop("trailing stop, object alongside")
        if gap <= 0.5 or gap >= length / 2:
            raise ValueError("unsafe or ambiguous trailing gap")
        # Race overlay dynamic_controller.yaml, with I=0. No blind driving
        # or forced crawl toward a static object. Never raise a local cap.
        v = 0.0 if target.is_static else target.vs
        cap = min(cap, v + 0.5 * (gap - 1.5 - 0.10 * speed) - 0.25 * (vs - v))
    if cap <= 0:
        if all(target.is_static for target in targets):
            raise ObstacleStop("trailing stop")
        raise ValueError("trailing stop")
    return cap


class Reference:
    """History breaks ties near crossings, never supplies a missing path."""

    def __init__(self, *, max_offset=0.5, max_segment=1.0, braking=2.0,
                 max_projection_jump=0.5, recovery_limit=1.2, recovery_exit=0.1,
                 recovery_heading=1.05, recovery_exit_heading=0.20, recovery_speed=0.55,
                 overtake_lateral_accel=2.0, track_lateral_accel=3.5,
                 track_accel=1., track_speed_lead=.5, launch_speed=0.):
        values = np.array([max_offset, max_segment, braking, max_projection_jump,
                           recovery_limit, recovery_exit, recovery_heading,
                           recovery_exit_heading, recovery_speed, overtake_lateral_accel,
                           track_lateral_accel, track_accel, track_speed_lead])
        if (not np.all(np.isfinite(values)) or np.any(values <= 0)
                or not recovery_exit < max_offset < recovery_limit
                or not recovery_exit_heading < recovery_heading < np.pi / 2):
            raise ValueError("invalid reference settings")
        self.max_offset = max_offset
        self.max_projection_jump = max_projection_jump
        self.recovery_limit = recovery_limit
        self.recovery_exit = recovery_exit
        self.recovery_heading = recovery_heading
        self.recovery_exit_heading = recovery_exit_heading
        self.recovery_speed = recovery_speed
        self.overtake_lateral_accel = overtake_lateral_accel
        self.track_lateral_accel = track_lateral_accel
        self.track_accel = track_accel
        self.track_speed_lead = track_speed_lead
        self.launch_speed = launch_speed  # m/s, reference floor when pulling away
        self.max_segment = max_segment    # m, reject disconnected local paths
        self.braking = braking            # m/s² for approaching a path end
        self.reset()

    def reset(self):
        self._previous = None
        self._boundary = None
        self.recovering = False
        self.offset = 0.

    def check_reentry(self, states, wheelbase):
        """Compare the horizon end to the same open polyline, not a timed target."""
        xy = self._forward
        delta = np.diff(xy, axis=0)
        rel = states[-1, :2] - xy[:-1]
        frac = np.clip((rel * delta).sum(axis=1) / (delta * delta).sum(axis=1), 0., 1.)
        errors = np.linalg.norm(rel - frac[:, None] * delta, axis=1)
        i = int(np.argmin(errors))
        end_error = float(errors[i])
        # Crossing the line with a large heading error is not yet a merge.
        # Inside the regular tracking band allow unwinding of heading error.
        end_yaw = wrap(states[-1, 2] - np.arctan2(delta[i, 1], delta[i, 0]))
        better = (end_error**2 + (wheelbase * end_yaw)**2
                  < self.offset**2 + (wheelbase * self.heading_error)**2)
        if not np.isfinite(end_error) or not (end_error < self.offset or
                (self.offset < self.max_offset and end_error < self.max_offset and better)):
            raise ValueError("recovery prediction not closing on local path")
        return end_error

    def clearance(self, z, length, width):
        """Approximate nearest side margin in m, diagnostic only.

        Straight local boundaries and body centered at the CG are assumed.
        Planner offsets and missing boundaries do not yield a valid margin.
        """
        if self._boundary is None:
            return None
        x, y, yaw, left, right = self._boundary
        offset = (z[1] - y) * cos(yaw) - (z[0] - x) * sin(yaw)
        angle = z[2] - yaw
        half = 0.5 * (width * abs(cos(angle)) + length * abs(sin(angle)))
        return float(min(left - offset, right + offset) - half)

    def _project(self, data, z, track_length):
        # s_m is a global Frenet coordinate. Use local geometric arc for
        # sampling so the lap seam and laterally displaced paths stay valid.
        xy = data[:, :2]
        delta = np.diff(xy, axis=0)
        lengths = np.linalg.norm(delta, axis=1)
        if np.any(lengths > self.max_segment) or np.any(lengths < 1e-6):
            raise ValueError("disconnected local path")
        arc = np.r_[0., np.cumsum(lengths)]
        tangent = np.arctan2(delta[:, 1], delta[:, 0])
        f = np.clip(((z[:2] - xy[:-1]) * delta).sum(axis=1) / lengths**2, 0, 1)
        points = xy[:-1] + f[:, None] * delta
        distances = np.linalg.norm(points - z[:2], axis=1)
        alignment = np.cos(tangent - z[2])
        score = distances + 0.08 * (1 - alignment)
        score[alignment <= 1e-6] = np.inf
        # Preference for the same branch at self-intersections. Retain no
        # index into the previous observation's sliding waypoint window.
        if self._previous is not None:
            position, projection, previous_s = self._previous
            expected = projection + z[:2] - position
            jumps = np.linalg.norm(points - expected, axis=1)
            score += 0.1 * jumps
            if track_length is not None and np.isfinite(track_length) and track_length > 1:
                ds = data[:-1, 5] - previous_s
                ds = (ds + track_length / 2) % track_length - track_length / 2
                score += 0.05 * np.minimum(abs(ds), 1.)
        i = int(np.argmin(score))
        if not np.isfinite(score[i]) or distances[i] >= self.recovery_limit:
            raise ValueError("local path too far or behind")
        if self._previous is not None and jumps[i] >= self.max_projection_jump:
            self._previous = None
            raise ValueError("local path jump")
        self.offset = float(distances[i])
        self.heading_error = abs(wrap(tangent[i] - z[2]))
        # Keep the low-speed cap until settled. Do not mistake a gap ahead
        # of the car, a reversed path or an unrelated branch for lateral drift.
        settled = self.offset <= self.recovery_exit and self.heading_error <= self.recovery_exit_heading
        # Round to millimetres at entry: projection onto a chord of a curve
        # can put a nominal 0.50 m lateral displacement just inside the band.
        self.recovering = (round(self.offset, 3) >= self.max_offset
                           or (self.recovering and not settled))
        if self.recovering:
            along = np.dot(points[i] - z[:2], delta[i]) / lengths[i]
            if alignment[i] < cos(self.recovery_heading) or abs(along) >= self.max_offset:
                raise ValueError("recovery heading or longitudinal gap")
            self._forward = xy[i:]
        self._previous = (z[:2].copy(), points[i], data[i, 5])

        # Some generated paths have placeholder headings. Fall back to
        # geometric tangents there, using unwrapped angles before interpolation.
        geometric = np.r_[tangent, tangent[-1]]
        heading = data[:, 2]
        heading[:] = np.unwrap(np.where(np.cos(heading - geometric) > 0.8,
                                        heading, geometric))
        heading += z[2] + wrap(heading[i] - z[2]) - heading[i]
        return arc, arc[i] + f[i] * lengths[i]

    def build(self, strategy, z, intervals, speed_max, frenet=None, track_length=None, track=None):
        """Return (N+1,5) [X,Y,yaw,v,kappa], or raise ValueError for a stop.

        frenet=(s, vs) must be fresh for TRAILING. The caller owns timeouts.
        """
        self._boundary = None
        mode = strategy.state
        if mode not in ('GB_TRACK', 'START', 'OVERTAKE', 'RECOVERY', 'TRAILING'):
            raise ValueError(f"unsupported or stop state {mode}")
        z = np.asarray(z, dtype=float)
        intervals = np.asarray(intervals, dtype=float)
        if (z.shape != (7,) or not np.all(np.isfinite(z)) or intervals.ndim != 1
                or not intervals.size or np.any(intervals <= 0) or not np.all(np.isfinite(intervals))
                or not np.isfinite(speed_max) or speed_max <= 0):
            raise ValueError("invalid reference input")
        if mode == 'TRAILING':
            cap = trailing_cap(strategy.trailing_targets, frenet, track_length, z[3])
            speed_max = min(speed_max, cap)
        data = _path(strategy.local_wpnts)
        if mode == 'GB_TRACK' and data[0, 3] == 0.:
            # The nearest waypoint can be just behind the axle.
            raise ValueError("stop waypoint at strategy origin")
        if track is not None:
            data = track.path(data, mode)
        arc, start = self._project(data, z, track_length)
        if self.recovering:
            speed_max = min(speed_max, self.recovery_speed)
        v = np.minimum(data[:, 3], speed_max)
        plan_speed = track is not None and mode in ('GB_TRACK', 'OVERTAKE') and not self.recovering
        if plan_speed:
            # Limit the speed reference to a reachable acceleration from this
            # tick, including the exit from a local overtaking spline.
            start_speed = max(max(0., z[3]) + self.track_speed_lead, self.launch_speed)
            reachable = start_speed**2 + 2*self.track_accel*np.maximum(0., arc-start)
            v = np.minimum(v, np.sqrt(reachable))
        if mode == 'OVERTAKE' or plan_speed:
            # Local splines can reverse curvature quickly. Apply their tighter
            # lateral budget before propagating braking back to the approach.
            lateral = self.overtake_lateral_accel if mode == 'OVERTAKE' else self.track_lateral_accel
            curve = np.maximum(np.abs(data[:, 4]), 1e-6)
            v = np.minimum(v, np.sqrt(lateral / curve))
        # StateMachine.update_velocity seeds v_start with cur_vs. A lone
        # initial zero with positive acceleration can mean departure from
        # rest on a replanned line. An explicit stop must remain a stop.
        if (mode != 'GB_TRACK' and 0 <= z[3] < 0.1 and start < arc[1]
                and v[0] < 0.1 and data[0, 8] > 0 and v[1] > v[0]):
            v[0] = min(v[1], 0.2)
        stops = np.flatnonzero((v == 0) & (arc >= start))
        end = arc[stops[0]] if stops.size else arc[-1]
        # Respect even a single low-speed waypoint between two horizon
        # samples. The braking envelope propagates caps back in distance.
        v[-1] = 0.
        envelope = np.minimum.accumulate((v**2 + 2 * self.braking * arc)[::-1])[::-1]
        v2 = np.maximum(0., envelope - 2 * self.braking * arc)
        # Optimization consumes this spatial table, independent of the times
        # at which the nominal speed profile reaches each waypoint.
        self.spatial = data[arc <= end, :8].copy()
        self.spatial[:, 3] = np.sqrt(v2[:len(self.spatial)])
        self.spatial[:, 5] = arc[:len(self.spatial)]-start
        dist = np.empty(len(intervals) + 1)
        dist[0] = start
        for i, dt in enumerate(intervals):
            speed = sqrt(np.interp(dist[i], arc, v2))
            dist[i + 1] = min(end, dist[i] + speed * dt)
        ref = np.empty((len(dist), 5))
        for j in (0, 1, 2, 4):
            ref[:, j] = np.interp(dist, arc, data[:, j])
        ref[:, 3] = np.minimum(speed_max, np.sqrt(np.interp(dist, arc, v2)))
        if ref[0, 3] < 1e-5:
            raise PathStop("stop waypoint or path end")

        if mode == 'GB_TRACK':
            left = np.interp(start, arc, data[:, 6])
            right = np.interp(start, arc, data[:, 7])
            if min(left, right) > 0:
                self._boundary = (*ref[0, :3], left, right)
        return ref
