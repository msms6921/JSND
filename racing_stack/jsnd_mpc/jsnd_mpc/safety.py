"""ROS-independent guards. Timestamp units are integer nanoseconds (ROS clock);
deadlines use monotonic seconds and are independent of that clock."""
from collections import OrderedDict
from math import atan2, hypot
from time import monotonic

import numpy as np

from .reference import wrap


# Header frame of a zero command that only waits for an object to clear.
# simple_mux keeps autonomy armed for it, any other zero disarms.
OBSTACLE_WAIT = 'obstacle_wait'


def stamp(msg):
    t = msg.header.stamp
    return t.sec*1_000_000_000 + t.nanosec


def fresh(now, sample, max_age):
    return sample > 0 and 0 <= now-sample <= max_age*1e9


def check_static_path(msg, now, max_age, states, intervals, length, cfg):
    """Veto a near-term collision with a Gym overlay in any driving mode.

    Only the planner chooses the path. Check the predicted CG segments against
    the same discs as GymBridge._check_collision, plus the MPCC margin.
    Include the fastest speed through the reaction window, including its
    bracketing samples. The vehicle's top speed is not a stopping speed.
    """
    if msg is None or msg.header.frame_id != 'map' or not fresh(now, stamp(msg), max_age):
        raise ValueError('missing or stale static obstacles')
    if not msg.obstacles:
        return
    reaction = cfg['odom_age'] + cfg['static_reaction_s']
    end = np.searchsorted(np.cumsum(intervals), reaction) + 2
    speed = np.hypot(states[:end, 3], states[:end, 4]).max()
    distance = max(cfg['static_min_lookahead_m'], speed * reaction + speed**2 / (2 * cfg['braking']))
    xy = states[:, :2]
    delta = np.diff(xy, axis=0)
    ds = np.linalg.norm(delta, axis=1)
    start = np.r_[0., np.cumsum(ds[:-1])]
    # Clip the final segment to the lookahead. A stationary segment is a point.
    unit = np.divide(delta, ds[:, None], out=np.zeros_like(delta), where=ds[:, None] > 0)
    span = np.clip(distance - start, 0., ds)
    for obs in msg.obstacles:
        if (not np.isfinite([obs.x_m, obs.y_m, obs.size]).all()
                or obs.size <= 0 or not obs.is_visible):
            raise ValueError('invalid static obstacle')
        offset = [obs.x_m, obs.y_m] - xy[:-1]
        along = np.clip(np.sum(offset * unit, axis=1), 0., span)
        closest = np.linalg.norm(offset - along[:, None] * unit, axis=1)
        radius = (length + obs.size) / 2 + cfg['margin']
        if np.any((start <= distance) & (closest <= radius)):
            raise ValueError('static obstacle in predicted braking path')


def swept_discs(states, length, width):
    """Cover each linear CG segment and the vehicle at any yaw, in metres."""
    xy = states[:, :2]
    step = np.diff(xy, axis=0)
    return xy[:-1] + step / 2, (hypot(length, width) + np.linalg.norm(step, axis=1)) / 2


def check_recovery_obstacles(feeds, now, max_age, states, intervals, length, width):
    """Bound each swept segment against Gym virtual objects, in map metres.

    Dynamic boxes are inflated for motion at the reported speed, including
    measurement age. This is a veto, never a source of steering or waypoints.
    """
    center, sweep = swept_discs(states, length, width)
    for kind, msg in feeds.items():
        if (msg is None or msg.header.frame_id != 'map'
                or not fresh(now, stamp(msg), max_age)):
            raise ValueError(f'missing or stale {kind} recovery obstacles')
        if not msg.obstacles:
            continue
        elapsed = np.cumsum(intervals) + (now - stamp(msg)) * 1e-9
        for obs in msg.obstacles:
            if (not np.isfinite([obs.x_m, obs.y_m, obs.size, obs.vs]).all()
                    or obs.size <= 0 or not obs.is_visible):
                raise ValueError('invalid recovery obstacle')
            bound = obs.size / np.sqrt(2.)
            if kind == 'dynamic':
                # Gym publishes a detection box smaller than the opponent.
                bound = max(bound, hypot(.58, .31) / 2) + abs(obs.vs) * elapsed
            if np.any(np.linalg.norm(center - [obs.x_m, obs.y_m], axis=1) <= sweep + bound):
                raise ValueError(f'{kind} obstacle in recovery path')


class StatePair:
    """Join only exact Gym ticks. No extrapolation or stale lateral twist."""

    def __init__(self):
        self.clear()

    def clear(self):
        self.waiting = OrderedDict()
        self.latest = None
        self.timestamps = {}

    def add(self, channel, msg):
        t = stamp(msg)
        if t <= self.timestamps.get(channel, 0):
            self.clear()
            raise ValueError('non-increasing Gym stamp')
        self.timestamps[channel] = t
        bucket = self.waiting.setdefault(t, {})
        bucket[channel] = msg
        if len(self.waiting) > 12:
            self.waiting.popitem(last=False)
        if len(bucket) < 2:
            return None
        self.waiting.pop(t)
        odom, gt = bucket['odom'], bucket['gt']
        if (odom.header.frame_id != 'map' or odom.child_frame_id != 'base_link'
                or gt.header.frame_id != 'base_link'
                or list(gt.name) != ['vx', 'vy', 'r', 'delta'] or len(gt.position) != 4):
            raise ValueError('invalid Gym frame or fields')
        pose = odom.pose.pose
        q = pose.orientation
        if not 0.99 < hypot(q.x, q.y, q.z, q.w) < 1.01:
            raise ValueError('invalid quaternion')
        yaw = atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        z = np.array([pose.position.x, pose.position.y, yaw, *gt.position])
        speed = odom.twist.twist.linear.x
        if (not np.isfinite(z).all() or not np.isfinite(speed) or speed < 0
                or abs(speed-hypot(z[3], z[4])) > 1e-5):
            raise ValueError('invalid or reverse Gym state')
        if self.latest is not None:
            last, prev = self.latest
            if (t-last > 100_000_000 or np.linalg.norm(z[:2]-prev[:2]) > 0.40
                    or abs(wrap(z[2]-prev[2])) > 0.6):
                self.clear()
                raise ValueError('Gym reset or state gap')
        self.latest = t, z
        return self.latest


class Deadline:
    """One worker slot. Expired results are always discarded, never queued."""

    def __init__(self, timeout, fallback_grace=0.):
        self.timeout = timeout
        self.fallback_grace = fallback_grace
        self.allow_fallback = False
        self.fallback_retry = False
        self.future = None
        self.valid = False

    @property
    def fallback_deadline(self):
        return self.start+self.timeout+(self.fallback_grace if self.allow_fallback else 0.)

    def submit(self, executor, function, *args, allow_fallback=False):
        if self.future is not None:
            raise RuntimeError('solver still busy')
        self.start = monotonic()
        self.retried = False
        self.allow_fallback = allow_fallback and self.fallback_grace > 0.
        self.fallback_retry = False
        self.valid = True
        self.future = executor.submit(function, *args)

    def retry(self, executor, function, *args, fallback=False):
        """Replace a discarded result once, measured from the original tick."""
        if self.future is not None or self.valid or self.retried:
            raise RuntimeError('no retry slot')
        limit = self.fallback_deadline if fallback else self.start+self.timeout
        if (fallback and not self.allow_fallback) or monotonic() >= limit:
            raise TimeoutError('watchdog timeout')
        self.retried = True
        self.allow_fallback = fallback
        self.fallback_retry = fallback
        self.valid = True
        self.future = executor.submit(function, *args)

    def poll(self):
        if self.future is None:
            return None
        if self.valid and monotonic() >= self.fallback_deadline:
            self.valid = False
            raise TimeoutError('watchdog timeout')
        if not self.future.done():
            return None
        future, self.future = self.future, None
        if self.valid:
            self.valid = False
            return future.result()
        return None
