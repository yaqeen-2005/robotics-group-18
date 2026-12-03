"""LiDAR person candidates and the predicted-people costmap mask (no ROS needed).

    LaserScan --cluster()--> person-sized clusters --centre()--> Detection
    predicted disks --rasterize()--> OccupancyGrid data for a KeepoutFilter

A cluster is a run of consecutive returns with no jump between neighbours.
Size alone cannot tell a person from a rack leg, so these are only
*candidates*; the tracker decides who is a person by whether they move.
"""
import math
from typing import List, NamedTuple, Optional, Sequence, Tuple

import numpy as np


def cluster(ranges: Sequence[float], angle_min: float, angle_inc: float,
            range_min: float, range_max: float,
            gap: float = 0.15, gap_per_metre: float = 0.02,
            min_points: int = 3) -> List[np.ndarray]:
    """Split a scan into clusters of (x, y) points in the sensor frame.

    Neighbours further apart than gap + gap_per_metre * range start a new
    cluster (rays spread out with distance); so does any missing return.
    """
    r = np.asarray(ranges, dtype=float)
    a = angle_min + angle_inc * np.arange(len(r))
    valid = np.isfinite(r) & (r >= range_min) & (r < range_max)
    pts = np.stack([r * np.cos(a), r * np.sin(a)], axis=1)
    out, run = [], []
    for i in range(len(r)):
        if not valid[i]:
            if len(run) >= min_points:
                out.append(np.array(run))
            run = []
            continue
        if run and math.dist(run[-1], pts[i]) > gap + gap_per_metre * r[i]:
            if len(run) >= min_points:
                out.append(np.array(run))
            run = []
        run.append(pts[i])
    if len(run) >= min_points:
        out.append(np.array(run))
    return out


def person_sized(points: np.ndarray, min_width=0.1, max_width=0.9) -> bool:
    """A person seen from any side is 0.1-0.9 m across (two legs to a full body)."""
    width = float(np.linalg.norm(points[-1] - points[0]))
    return min_width <= width <= max_width


def centre(points: np.ndarray, depth=0.15) -> Tuple[float, float]:
    """Body centre: the LiDAR sees only the near surface, so push the mean back."""
    m = points.mean(axis=0)
    d = float(np.linalg.norm(m))
    if d < 1e-6:
        return float(m[0]), float(m[1])
    return float(m[0] + m[0] / d * depth), float(m[1] + m[1] / d * depth)


def candidates(ranges, angle_min, angle_inc, range_min, range_max) -> List[Tuple[float, float]]:
    """Person-sized cluster centres in the sensor frame."""
    return [centre(c) for c in cluster(ranges, angle_min, angle_inc, range_min, range_max)
            if person_sized(c)]


class Mask(NamedTuple):
    origin_x: float
    origin_y: float
    width: int
    height: int
    resolution: float
    data: List[int]           # row-major OccupancyGrid values, 0 = no extra cost


def disk_value(t: float, near: float = 0.5, horizon: float = 3.0) -> int:
    """Occupancy value for a disk predicted t seconds ahead.

    Where the person is about to be (t <= near) is lethal: drive into it and
    there will be a collision.  Further ahead the prediction is a hint, so the
    cost fades (80 -> 30) and the planner may still cross it if it must.
    """
    if t <= near:
        return 100
    f = min(1.0, (t - near) / max(horizon - near, 1e-6))
    return int(round(80 - 50 * f))


def rasterize(disks, resolution: float = 0.1, robot: Optional[Tuple[float, float]] = None,
              robot_clear: float = 0.8, near: float = 0.5, horizon: float = 3.0) -> Mask:
    """Draw (t, x, y, radius, id) disks into a mask; the highest value wins.

    The background is 0, never -1 (the OccupancyGrid "unknown" value): this
    mask must only ever add cost, and A* treats unknown cells as obstacles.
    KeepoutFilter only raises costs, so 0 leaves the obstacle layer as it is.

    Cells within robot_clear of the robot are left alone: a person right next
    to the robot must not put the robot itself inside a lethal area (the
    planner could not start, and collision_monitor already guards that zone).
    """
    if not disks:
        return Mask(0.0, 0.0, 1, 1, resolution, [0])
    xmin = min(d[1] - d[3] for d in disks)
    xmax = max(d[1] + d[3] for d in disks)
    ymin = min(d[2] - d[3] for d in disks)
    ymax = max(d[2] + d[3] for d in disks)
    ox = math.floor(xmin / resolution) * resolution
    oy = math.floor(ymin / resolution) * resolution
    w = int(math.ceil((xmax - ox) / resolution)) + 1
    h = int(math.ceil((ymax - oy) / resolution)) + 1
    grid = np.zeros((h, w), dtype=np.int16)
    cx = ox + (np.arange(w) + 0.5) * resolution
    cy = oy + (np.arange(h) + 0.5) * resolution
    X, Y = np.meshgrid(cx, cy)
    for t, x, y, r, _ in disks:
        inside = (X - x) ** 2 + (Y - y) ** 2 <= r * r
        np.maximum(grid, np.where(inside, disk_value(t, near, horizon), 0), out=grid)
    if robot is not None:
        grid[(X - robot[0]) ** 2 + (Y - robot[1]) ** 2 <= robot_clear ** 2] = 0
    return Mask(ox, oy, w, h, resolution, grid.ravel().tolist())
