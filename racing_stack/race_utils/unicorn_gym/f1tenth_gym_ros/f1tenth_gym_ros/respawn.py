"""Select a local crash recovery pose on Gym's closed raceline."""

import math

import numpy as np


def respawn_pose(line, xy, obstacles, half_length, half_width, grid, origin, resolution):
    """Walk upstream 2–4 m and return a clear (x, y, yaw), or hold.

    The first 2 m leave room for the static planner's approach. Bound the
    search to avoid jumping to an unrelated stretch of track. Grid rows start
    at the bottom, as in the bridge's OccupancyGrid.
    """
    if (grid is None or not np.isfinite(line).all() or not np.isfinite(xy).all()
            or not np.isfinite([*origin, resolution, half_length, half_width]).all()
            or min(resolution, half_length, half_width) <= 0
            or not np.isfinite(obstacles).all() or any(r < 0 for _, _, r in obstacles)):
        return None

    nearest = np.argmin(np.sum((line[:, :2] - xy) ** 2, axis=1))
    previous = line[nearest, :2]
    distance = 0.
    for offset in range(1, len(line)):
        point = line[(nearest - offset) % len(line)]
        x, y, yaw = point
        distance += math.dist(previous, point[:2])
        previous = point[:2]
        if distance > 4.:
            break
        if distance < 2.:
            continue
        # Bridge collision radii, plus 15 cm beyond contact on reset.
        if any(math.hypot(x - ox, y - oy) <= half_length + radius + .15
               for ox, oy, radius in obstacles):
            continue

        # Require the full axis-aligned bounding box of the rotated car to
        # be inside the map and free, using the same threshold as /map.
        c, s = abs(math.cos(yaw)), abs(math.sin(yaw))
        dx, dy = c * half_length + s * half_width, s * half_length + c * half_width
        x0, x1 = (math.floor((x - origin[0] + d) / resolution) for d in (-dx, dx))
        y0, y1 = (math.floor((y - origin[1] + d) / resolution) for d in (-dy, dy))
        if (0 <= x0 <= x1 < grid.shape[1] and 0 <= y0 <= y1 < grid.shape[0]
                and np.all(grid[y0:y1+1, x0:x1+1] >= 128)):
            return point
    return None
