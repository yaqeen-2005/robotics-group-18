#!/usr/bin/env python3
"""Where does SLAM drift? Compare the SLAM pose and wheel odometry with Webots
ground truth along a drive, every 4 m travelled. The SLAM error is split into
along-track and sideways parts: a sideways error that grows with distance from
the start while the yaw error stays constant means the whole map is rotated.

    python3 src/g18_nav2/tools/record_slam_poses.py poses.jsonl     # while Nav2 drives
    python3 src/g18_nav2/tools/slam_drift.py poses.jsonl <run>/ground_truth.csv
"""
import bisect, csv, json, math, sys

START = (-38.0, -3.3, -math.pi / 2)        # parking bay = map and odom origin
c0, s0 = math.cos(START[2]), math.sin(START[2])


def wh(p):
    x, y, yaw = p
    return START[0] + c0 * x - s0 * y, START[1] + s0 * x + c0 * y, math.remainder(START[2] + yaw, math.tau)


rows = []
for l in open(sys.argv[1]):
    try:
        rows.append(json.loads(l))
    except ValueError:
        pass
gt = [(float(r['time_s']), float(r['x_m']), float(r['y_m']), float(r['yaw_rad']))
      for r in csv.DictReader(open(sys.argv[2])) if r['id'] == 'TRANSPORT_ROBOT']
ts = [g[0] for g in gt]


def truth(t):
    i = min(max(bisect.bisect_left(ts, t), 1), len(gt) - 1)
    a, b = gt[i - 1], gt[i]
    f = 0 if b[0] == a[0] else min(max((t - a[0]) / (b[0] - a[0]), 0), 1)
    return a[1] + f * (b[1] - a[1]), a[2] + f * (b[2] - a[2]), a[3] + f * math.remainder(b[3] - a[3], math.tau)


print(f'{"t":>6} {"dist":>6} {"truth x,y,yaw":>22} | {"SLAM err":>8} {"along":>6} {"side":>6} {"yaw":>6} | '
      f'{"odom err":>8} {"yaw":>6}')
travelled, prev, last_print = 0.0, None, -1e9
worst = (0, None)
for r in rows:
    g = truth(r['t'])
    if prev:
        travelled += math.dist(prev[:2], g[:2])
    prev = g
    m, o = wh(r['map']), wh(r['odom'])
    ex, ey = m[0] - g[0], m[1] - g[1]
    along = ex * math.cos(g[2]) + ey * math.sin(g[2])         # error in the driving direction
    side = -ex * math.sin(g[2]) + ey * math.cos(g[2])         # error sideways (left +)
    err = math.hypot(ex, ey)
    if err > worst[0]:
        worst = (err, r['t'])
    if travelled - last_print >= 4.0 or r is rows[-1]:
        last_print = travelled
        print(f'{r["t"]:6.0f} {travelled:6.1f} ({g[0]:6.1f},{g[1]:5.1f},{math.degrees(g[2]):5.0f}) | '
              f'{err:8.2f} {along:6.2f} {side:6.2f} {math.degrees(math.remainder(m[2] - g[2], math.tau)):6.1f} | '
              f'{math.dist(o[:2], g[:2]):8.2f} {math.degrees(math.remainder(o[2] - g[2], math.tau)):6.1f}')
print(f'worst SLAM error {worst[0]:.2f} m at t={worst[1]:.0f} s')
