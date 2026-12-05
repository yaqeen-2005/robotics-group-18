#!/usr/bin/env python3
"""Send GSNet's doc/example_data scene to a running gsnet_server.py and print the grasps.

No ROS needed (numpy + Pillow). Uses the same preprocessing as the original
grasp_real.py: official intrinsics, workspace_mask.png, 15000 random points.

  python example_client.py --port 50051
"""
import argparse
import os
import sys
import time

import numpy as np
from PIL import Image

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.abspath(os.path.join(HERE, "..")))
from gsnet_grasp import geometry as g  # noqa: E402
from gsnet_grasp.backends import RemoteBackend  # noqa: E402
from gsnet_grasp.paths import example_data  # noqa: E402

# doc/example_data/meta.mat (RealSense D435 split of GraspNet-1Billion)
FX, FY, CX, CY, SCALE = 631.54864502, 631.20751953, 638.43517329, 366.49904066, 1000.0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--data", default=None, help="default: <graspness>/doc/example_data")
    ap.add_argument("--port", type=int, default=50051)
    ap.add_argument("--max-grasps", type=int, default=10)
    ap.add_argument("--collision-thresh", type=float, default=0.01)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--save", default="", help="optional .npy to save the returned rows")
    a = ap.parse_args()
    a.data = a.data or example_data()

    depth = np.array(Image.open(os.path.join(a.data, "depth.png")))
    mask_img = np.array(Image.open(os.path.join(a.data, "workspace_mask.png"))).astype(bool)
    cloud = g.depth_to_cloud(depth, FX, FY, CX, CY, SCALE)
    m = g.workspace_mask(cloud[..., 2], mask_image=mask_img)
    pts = cloud[m]
    sampled = g.sample_points(pts, 15000, np.random.default_rng(a.seed)).astype(np.float32)
    print(f"{len(pts)} workspace points -> 15000 sampled; "
          f"cloud z range {pts[:, 2].min():.3f}..{pts[:, 2].max():.3f} m")

    t0 = time.time()
    rows = RemoteBackend(port=a.port, timeout=120).detect(
        sampled, max_grasps=a.max_grasps, collision_thresh=a.collision_thresh)
    print(f"{len(rows)} grasps in {1000 * (time.time() - t0):.0f} ms (round trip)")
    lo, hi = pts.min(0), pts.max(0)
    for k, r in enumerate(rows):
        t = r[13:16]
        approach = r[4:13].reshape(3, 3)[:, 0]
        inside = bool(np.all((t >= lo - 0.02) & (t <= hi + 0.02)))
        print(f"#{k}: score={r[0]:.3f} width={r[1] * 100:.1f}cm depth={r[3] * 100:.1f}cm "
              f"t=({t[0]:+.3f},{t[1]:+.3f},{t[2]:.3f}) approach=({approach[0]:+.2f},"
              f"{approach[1]:+.2f},{approach[2]:+.2f}) in_cloud_bbox={inside}")
    if a.save:
        np.save(a.save, rows)


if __name__ == "__main__":
    main()
