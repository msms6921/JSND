"""Conservative planar body checks against a snapshot of Gym's /map."""

from dataclasses import dataclass
from operator import index

import numpy as np


@dataclass(frozen=True)
class RecoveryMap:
    origin: np.ndarray
    resolution: float
    blocked: np.ndarray

    @classmethod
    def from_msg(cls, msg):
        """Accept axis-aligned Gym OccupancyGrid data in map coordinates only."""
        try:
            frame = msg.header.frame_id
            info = msg.info
            width, height = index(info.width), index(info.height)
            resolution = float(info.resolution)
            p, q = info.origin.position, info.origin.orientation
            origin = np.array([p.x, p.y, p.z], dtype=float)
            orientation = np.array([q.x, q.y, q.z, abs(q.w)], dtype=float)
            cells = np.asarray(msg.data)
        except (AttributeError, TypeError, ValueError, OverflowError) as exc:
            raise ValueError("malformed recovery map") from exc
        if frame != 'map':
            raise ValueError("recovery map frame must be map")
        if (not np.isfinite(origin).all() or origin[2] != 0.
                or not np.allclose(orientation, [0., 0., 0., 1.], atol=1e-8, rtol=0)):
            raise ValueError("recovery requires a planar map with zero origin yaw")
        if (min(width, height) < 1 or not np.isfinite(resolution) or resolution <= 0.
                or cells.shape != (height * width,) or cells.dtype.kind not in 'iu'
                or cells.min() < -1 or cells.max() > 100):
            raise ValueError("invalid recovery map resolution, size or occupancy")
        # Gym already flips the image to a bottom-left grid origin. Only 0
        # is known free. Snapshot the data, including any newly drawn walls.
        return cls(origin[:2], resolution, (cells != 0).reshape(height, width))

    def check(self, states, length, width):
        """Reject a blocked swept footprint, with the CG at body center.

        Between samples, assume a linear center path and shortest yaw rotation.
        Enclose the entire interpolated sweep in the midpoint heading frame.
        These bounds can reject a close pass. They cannot predict dynamic
        obstacles or deviations of the actual motion from the interpolation.
        """
        try:
            states = np.asarray(states, dtype=float)
            size = np.array([length, width], dtype=float)
        except (TypeError, ValueError, OverflowError) as exc:
            raise ValueError("invalid recovery states or dimensions") from exc
        if (states.ndim != 2 or states.shape[1] != 7 or not len(states)
                or not np.isfinite(states).all() or size.shape != (2,)
                or not np.isfinite(size).all() or size.min() <= 0.):
            raise ValueError("invalid recovery states or dimensions")

        # Work in grid units. A lone measurement is a zero-length sweep.
        samples = states if len(states) > 1 else np.repeat(states, 2, axis=0)
        with np.errstate(over='ignore', invalid='ignore'):
            xy = (samples[:, :2] - self.origin) / self.resolution
            center = (xy[1:] + xy[:-1]) * .5
            dx, dy = (np.diff(xy, axis=0) * .5).T
            turn = ((np.diff(samples[:, 2]) + np.pi) % (2 * np.pi) - np.pi) * .5
            yaw = samples[:-1, 2] + turn
            c, s = np.cos(yaw), np.sin(yaw)

            # Body projection grows by at most the other half-dimension
            # times sin(half turn), plus the projected center displacement.
            a, b = size / (2. * self.resolution)
            rotation = np.abs(np.sin(turn))
            front = a + b * rotation + np.abs(dx * c + dy * s)
            side = b + a * rotation + np.abs(dy * c - dx * s)
            span = np.column_stack((abs(c) * front + abs(s) * side,
                                    abs(s) * front + abs(c) * side))
            # A cell touching the swept rectangle counts as blocked.
            lo = np.floor(center - span - 1e-9)
            hi = np.floor(center + span + 1e-9)
        if not ((lo >= 0.).all() and (hi < self.blocked.shape[::-1]).all()):
            raise ValueError("vehicle footprint outside map")

        # The crop tests the two grid axes of the separating-axis test.
        # Test the remaining two body axes on the entire square cells.
        cell = .5 * (abs(c) + abs(s)) + 1e-9
        for i, ((x0, y0), (x1, y1)) in enumerate(zip(lo.astype(int), hi.astype(int))):
            rows, cols = np.nonzero(self.blocked[y0:y1+1, x0:x1+1])
            if not len(rows):
                continue
            x = cols + (x0 + .5 - center[i, 0])
            y = rows + (y0 + .5 - center[i, 1])
            along = abs(c[i] * x + s[i] * y) <= front[i] + cell[i]
            across = abs(c[i] * y - s[i] * x) <= side[i] + cell[i]
            if (along & across).any():
                raise ValueError("vehicle footprint intersects occupied or unknown map cell")
