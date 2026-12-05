#!/usr/bin/env python3
"""Replay recorded scans through the people detector + tracker and score them.

    python3 tools/people_replay.py scans.jsonl results/final/<run>/ground_truth.csv
    python3 tools/people_replay.py scans.jsonl gt.csv --max-range 12 --margin -99 \
        --idle 1e9 --unseen 1e9                       # before the 3 Dec tuning

No ROS needed: it runs the same people_detect.candidates() and PeopleTracker
the node uses, on scans recorded by tools/record_people_scans.py, and scores
the reported movers against the Webots ground truth of the same run.

  false    a reported mover farther than 1 m from every worker and farther than
           2.2 m from every forklift centre (forklifts are 2.15 m in radius)
  recall   of the moments a walking actor was within 7 m and inside the LiDAR's
           field of view, the share with a reported mover nearby (occlusion by
           shelves is not modelled, so this understates the real recall)
  pos err  distance from a matched mover to the actor's centre
  1s err   distance from the 1 s prediction to where the actor really was

The map frame is the robot's start pose (go_to.START unless --start is given).
"""
import argparse
import bisect
import collections
import csv
import json
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from g18_nav2.people import Detection, Params, PeopleTracker  # noqa: E402
from g18_nav2.people_detect import candidates  # noqa: E402

START = (-38.0, -3.3, -90.0)   # = g18_nav2.go_to.START (importing it needs rclpy)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('scans')
    ap.add_argument('ground_truth')
    ap.add_argument('--start', type=float, nargs=3, default=START, metavar=('X', 'Y', 'YAW_DEG'))
    ap.add_argument('--max-range', type=float, default=8.0)
    ap.add_argument('--margin', type=float, default=0.3,
                    help='foreground margin, m (-99 = off; 0 still rejects occluded clusters)')
    ap.add_argument('--idle', type=float, default=Params.mover_idle)
    ap.add_argument('--unseen', type=float, default=Params.report_unseen)
    a = ap.parse_args()

    sx0, sy0, syaw0 = a.start[0], a.start[1], math.radians(a.start[2])

    def to_map(x, y):
        dx, dy = x - sx0, y - sy0
        c, s = math.cos(-syaw0), math.sin(-syaw0)
        return c * dx - s * dy, s * dx + c * dy

    gt = collections.defaultdict(lambda: ([], []))
    for r in csv.DictReader(open(a.ground_truth)):
        if r['id'].startswith(('WRK', 'FLT')):
            ts, ps = gt[r['id']]
            ts.append(float(r['time_s']))
            ps.append(to_map(float(r['x_m']), float(r['y_m'])))

    def at(i, t):
        ts, ps = gt[i]
        k = bisect.bisect_left(ts, t)
        if k == 0 or k >= len(ts) or ts[k] - ts[k - 1] > 2:
            return None
        f = (t - ts[k - 1]) / (ts[k] - ts[k - 1])
        return (ps[k - 1][0] + f * (ps[k][0] - ps[k - 1][0]),
                ps[k - 1][1] + f * (ps[k][1] - ps[k - 1][1]))

    def radius(i):
        return 2.2 if i in ('FLT_N', 'FLT_S') else 1.0

    tracker = PeopleTracker(Params(mover_idle=a.idle, report_unseen=a.unseen))
    reports = false = seen = hit = 0
    pos, ahead, pending, ids = [], [], [], collections.defaultdict(set)
    scans = [json.loads(line) for line in open(a.scans)]
    for sc in scans:
        t = sc['t']
        sx, sy, syaw = sc['pose']
        c, s = math.cos(syaw), math.sin(syaw)
        ranges = [x if x is not None else float('inf') for x in sc['r']]
        dets = [Detection(sx + c * x - s * y, sy + s * x + c * y)
                for x, y in candidates(ranges, sc['amin'], sc['inc'], sc['rmin'], sc['rmax'],
                                       max_range=a.max_range, margin=a.margin)]

        def in_view(x, y):
            b = math.remainder(math.atan2(y - sy, x - sx) - syaw, math.tau)
            return sc['amin'] <= b <= sc['amax'] and math.hypot(x - sx, y - sy) <= 11

        tracker.update(t, dets, in_view)
        for due, who, w in [p for p in pending if p[0] <= t]:
            g = at(who, due)
            if g:
                ahead.append(math.dist(w, g))
        pending = [p for p in pending if p[0] > t]
        movers = tracker.movers
        for m in movers:
            reports += 1
            cand = [(math.dist(m.position, at(i, t)) - radius(i), i) for i in gt if at(i, t)]
            d, who = min(cand) if cand else (99, None)
            if d > 0:
                false += 1
                continue
            pos.append(d + radius(who))
            ids[who].add(m.id)
            w = m.predict(1.0)[-1]
            pending.append((t + 1.0, who, (w.x, w.y)))
        for i in gt:
            g, g_before = at(i, t), at(i, t - 1.0)
            if not g or not g_before or math.dist(g, g_before) < 0.2:
                continue                       # standing actors: LiDAR alone cannot flag them
            b = math.remainder(math.atan2(g[1] - sy, g[0] - sx) - syaw, math.tau)
            if abs(b) > 1.5 or math.dist(g, (sx, sy)) > 7:
                continue
            seen += 1
            hit += any(math.dist(m.position, g) < radius(i) for m in movers)

    def mean(v):
        return sum(v) / len(v) if v else float('nan')

    print(f'{len(scans)} scans over {scans[-1]["t"] - scans[0]["t"]:.0f} s')
    print(f'mover reports {reports}, false {false} ({false / max(reports, 1):.0%})')
    print(f'recall {hit}/{seen} ({hit / max(seen, 1):.0%})')
    print(f'position error {mean(pos):.2f} m, 1 s prediction error {mean(ahead):.2f} m')
    print('track ids per actor:', {k: len(v) for k, v in sorted(ids.items())})


if __name__ == '__main__':
    main()
