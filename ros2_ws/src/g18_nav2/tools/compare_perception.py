#!/usr/bin/env python3
"""Compare Yaqeen's perception (WheelOdometry, SensorInterface) with Peifeng's
(DifferentialDriveOdometry, OccupancyMapper/LiveMapper) on one recorded drive,
against Webots ground truth.

Record a drive first (sim running, Nav2 driving), then compare:

    python3 src/g18_nav2/tools/record_slam_sensors.py drive.jsonl        # Ctrl+C to stop
    python3 src/g18_nav2/tools/compare_perception.py drive.jsonl <run>/ground_truth.csv

The ground truth CSV is in the bridge's results folder (results/final/<run>/).
Only the comparison reads ground truth; the code under test never does.
"""
import bisect, csv, json, math, sys, tempfile
from pathlib import Path

REPO = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(REPO))
sys.path.insert(0, str(REPO / 'webots/controllers/pallet_robot'))
from webots.localization.odometry import DifferentialDriveOdometry       # Peifeng
from webots.localization.live_mapping import LiveMapper                  # Peifeng
from odometry import WheelOdometry                                       # Yaqeen
from sensor_interface import SensorInterface                             # Yaqeen

log, gt_csv = sys.argv[1], sys.argv[2]
lines = open(log).read().splitlines()
meta = json.loads(lines[0])
rows = []
for l in lines[1:]:
    try:
        rows.append(json.loads(l))
    except ValueError:
        pass
gt = [(float(r['time_s']), float(r['x_m']), float(r['y_m']), float(r['yaw_rad']))
      for r in csv.DictReader(open(gt_csv)) if r['id'] == 'TRANSPORT_ROBOT']
gt_t = [g[0] for g in gt]


def truth(t):
    i = min(max(bisect.bisect_left(gt_t, t), 1), len(gt) - 1)
    a, b = gt[i - 1], gt[i]
    f = 0 if b[0] == a[0] else min(max((t - a[0]) / (b[0] - a[0]), 0), 1)
    yaw = a[3] + f * math.remainder(b[3] - a[3], math.tau)
    return a[1] + f * (b[1] - a[1]), a[2] + f * (b[2] - a[2]), yaw


start = truth(rows[0]['time_s'])
c0, s0 = math.cos(start[2]), math.sin(start[2])


def to_wh(p):
    x, y, yaw = p
    return start[0] + c0 * x - s0 * y, start[1] + s0 * x + c0 * y, start[2] + yaw


def report(name, traj):
    """traj: [(t, x, y, yaw)] in the warehouse frame."""
    pos = [math.dist(p[1:3], truth(p[0])[:2]) for p in traj]
    hd = [abs(math.degrees(math.remainder(p[3] - truth(p[0])[2], math.tau))) for p in traj]
    print(f'  {name:44s} pos err mean {sum(pos)/len(pos):5.2f} max {max(pos):5.2f} final {pos[-1]:5.2f} m | '
          f'heading mean {sum(hd)/len(hd):5.1f} max {max(hd):5.1f} final {hd[-1]:5.1f} deg')
    return pos[-1]


dist = sum(math.dist(truth(a['time_s'])[:2], truth(b['time_s'])[:2]) for a, b in zip(rows[::10], rows[10::10]))
turn = sum(abs(math.remainder(truth(b['time_s'])[2] - truth(a['time_s'])[2], math.tau))
           for a, b in zip(rows[::10], rows[10::10]))
print(f'drive: {len(rows)} scans, {rows[-1]["time_s"] - rows[0]["time_s"]:.0f} s, '
      f'{dist:.0f} m, {math.degrees(turn):.0f} deg of turning (ground truth)')

# ---------------------------------------------------------------- 1. odometry only
print('== 1. wheel odometry only (no LiDAR)')
peifeng = DifferentialDriveOdometry(0.15, meta['wheel_track_m'])
peifeng_cal = DifferentialDriveOdometry(0.15, 0.911)
yaqeen = WheelOdometry(0.15, 0.911)
tp, tc, ty = [], [], []
for r in rows:
    l, rr = r['wheel_angles_rad']
    t = r['time_s']
    tp.append((t, *to_wh(peifeng.update(l, rr))))
    tc.append((t, *to_wh(peifeng_cal.update(l, rr))))
    yaqeen.update(l, rr, t)
    ty.append((t, *to_wh(yaqeen.get_pose())))
report('Peifeng DifferentialDriveOdometry, track 0.82', tp)
report('Yaqeen  WheelOdometry, track 0.911', ty)
report('Peifeng code with Yaqeen track 0.911', tc)
print(f'  Yaqeen vs Peifeng-with-0.911 max difference: '
      f'{max(math.dist(a[1:3], b[1:3]) for a, b in zip(ty, tc)):.2e} m (same maths?)')

# ---------------------------------------------------------------- 2. LiDAR points
print('== 2. LiDAR endpoints: Yaqeen SensorInterface vs Peifeng OccupancyMapper geometry')
lid = meta['lidar']
si = SensorInterface(lid['horizontal_resolution'], lid['horizontal_fov_rad'], lid['min_range_m'], lid['max_range_m'])


class StubOdom:
    def get_pose(self): return (0.0, 0.0, 0.0)
    def get_velocity(self): return (0.0, 0.0)


worst, n_pts = 0.0, 0
from webots.localization.mapping import OccupancyMapper
om = OccupancyMapper(lid, 0.1)
for r in rows[::50]:
    ranges = [math.inf if v is None else v for v in r['ranges_m']]
    frame = si.capture(r['time_s'], ranges, StubOdom(), True)
    mine = [(om.offset_x + d * math.cos(b), om.offset_y + d * math.sin(b))
            for b, d in zip(om.bearings, ranges) if om.min_range <= d < om.max_range]
    theirs = list(frame.points_base_m)
    if len(mine) == len(theirs):
        worst = max([worst] + [math.dist(a, b) for a, b in zip(mine, theirs)])
    else:
        print(f'  point count differs: Peifeng {len(mine)} Yaqeen {len(theirs)}')
    n_pts += len(theirs)
print(f'  {n_pts} points in {len(rows[::50])} scans, max difference {worst:.2e} m')


# ---------------------------------------------------------------- 3. live mapper (scan matching)
print("== 3. Peifeng's LiveMapper (scan matching) with each odometry")


class FakeLidar:
    def __init__(self): self.ranges = []
    def getMinRange(self): return lid['min_range_m']
    def getMaxRange(self): return lid['max_range_m']
    def getHorizontalResolution(self): return lid['horizontal_resolution']
    def getFov(self): return lid['horizontal_fov_rad']
    def getRangeImage(self): return self.ranges


class YaqeenAdapter:
    """LiveMapper calls odom.update(left, right) -> pose; WheelOdometry also wants time."""
    def __init__(self): self.o, self.t = WheelOdometry(0.15, 0.911), 0.0
    def update(self, l, r):
        self.o.update(l, r, self.t)
        return self.o.get_pose()


def run_mapper(odom):
    fl = FakeLidar()
    out = Path(tempfile.mkdtemp()) / 'live.json'
    m = LiveMapper(fl, 0.15, meta['wheel_track_m'], start, out, {})
    if odom is not None:
        m.odom = odom
    for r in rows:
        fl.ranges = [math.inf if v is None else v for v in r['ranges_m']]
        if odom is not None:
            odom.t = r['time_s']
        m.update(r['time_s'], r['wheel_angles_rad'])
    return m.trajectory


tm_p = run_mapper(None)
report('LiveMapper + Peifeng odometry (0.82)', tm_p)
tm_y = run_mapper(YaqeenAdapter())
report('LiveMapper + Yaqeen WheelOdometry (0.911)', tm_y)
