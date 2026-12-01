#!/usr/bin/env python3
"""GSNet inference server. Runs in the GSNet Python env, NOT in the ROS env.

It needs only numpy + the GSNet stack (torch, MinkowskiEngine, pointnet2, knn,
graspnetAPI), no ROS. The ROS node sends a sampled point cloud (camera frame,
metres) and gets back GraspNet rows (Nx17), already collision-filtered,
NMS'd and sorted best-first.

  python gsnet_server.py            # finds <workspace>/third_party/graspness (or $GSNET_ROOT)
  python gsnet_server.py --gsnet-root /path/to/graspness \
      --checkpoint np15000_graspness1e-1_bs4_lr1e-3_viewres_dataaug_fps_14D_epoch10.tar

  python gsnet_server.py --mock      # no GPU / no GSNet: plumbing test only
"""
import argparse
import os
import socket
import sys
import time
import traceback

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
# protocol.py / backends.py are numpy-only, so they import fine in the GSNet env.
# Run this file from the source tree: src/gsnet_grasp/server/gsnet_server.py
sys.path.insert(0, os.path.abspath(os.path.join(HERE, "..")))
from gsnet_grasp import protocol  # noqa: E402
from gsnet_grasp.backends import mock_grasps  # noqa: E402
from gsnet_grasp.paths import graspness_root  # noqa: E402


class GSNet:
    def __init__(self, root, checkpoint, seed_feat_dim=512, voxel_size=0.005, device=None):
        root = os.path.abspath(os.path.expanduser(root))
        for p in (root, os.path.join(root, "utils"), os.path.join(root, "models"),
                  os.path.join(root, "pointnet2"), os.path.join(root, "knn"), os.path.join(root, "dataset")):
            sys.path.insert(0, p)
        import torch
        from graspnetAPI.graspnet_eval import GraspGroup
        from models.graspnet import GraspNet, pred_decode
        from dataset.graspnet_dataset import minkowski_collate_fn
        from collision_detector import ModelFreeCollisionDetector

        self.torch, self.GraspGroup, self.pred_decode = torch, GraspGroup, pred_decode
        self.collate, self.CD = minkowski_collate_fn, ModelFreeCollisionDetector
        self.voxel_size = voxel_size
        self.device = torch.device(device or ("cuda:0" if torch.cuda.is_available() else "cpu"))
        ckpt = checkpoint if os.path.isabs(checkpoint) else os.path.join(root, checkpoint)
        self.net = GraspNet(seed_feat_dim=seed_feat_dim, is_training=False).to(self.device)
        state = torch.load(ckpt, map_location=self.device)
        self.net.load_state_dict(state["model_state_dict"])
        self.net.eval()
        print(f"[gsnet] loaded {ckpt} (epoch {state.get('epoch')}) on {self.device}", flush=True)
        # The first forward pass loads/autotunes CUDA kernels (~15 s on an RTX 5070);
        # do it now so the first real request doesn't hit the client's timeout.
        t0 = time.time()
        rng = np.random.default_rng(0)
        fake = np.c_[rng.uniform(-0.2, 0.2, (15000, 2)), rng.uniform(0.3, 0.6, 15000)].astype(np.float32)
        self.detect(fake, max_grasps=1, collision_thresh=0.01, voxel_size_cd=0.01)
        print(f"[gsnet] warm-up done in {time.time() - t0:.1f} s", flush=True)

    def detect(self, cloud, max_grasps, collision_thresh, voxel_size_cd):
        cloud = cloud.astype(np.float32)
        data = {"point_clouds": cloud,
                "coors": cloud / self.voxel_size,
                "feats": np.ones_like(cloud)}
        batch = self.collate([data])
        for k in batch:
            if "list" in k:
                for i in range(len(batch[k])):
                    for j in range(len(batch[k][i])):
                        batch[k][i][j] = batch[k][i][j].to(self.device)
            else:
                batch[k] = batch[k].to(self.device)
        with self.torch.no_grad():
            preds = self.pred_decode(self.net(batch))[0].detach().cpu().numpy()
        gg = self.GraspGroup(preds)
        if collision_thresh > 0 and len(gg):
            mask = self.CD(cloud, voxel_size=voxel_size_cd).detect(
                gg, approach_dist=0.05, collision_thresh=collision_thresh)
            gg = gg[~mask]
        if len(gg) == 0:
            return np.zeros((0, 17), np.float32)
        gg = gg.nms().sort_by_score()
        return gg.grasp_group_array[:max_grasps].astype(np.float32)


class Mock:
    def detect(self, cloud, max_grasps, **_):
        return mock_grasps(cloud, max_grasps=max_grasps)


def serve(model, host, port):
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind((host, port))
    srv.listen(4)
    print(f"[gsnet] listening on {host}:{port}", flush=True)
    while True:
        conn, addr = srv.accept()
        with conn:
            try:
                req = protocol.recv_msg(conn)
                t0 = time.time()
                rows = model.detect(req["cloud"].reshape(-1, 3),
                                    max_grasps=int(req.get("max_grasps", 10)),
                                    collision_thresh=float(req.get("collision_thresh", 0.01)),
                                    voxel_size_cd=float(req.get("voxel_size_cd", 0.01)))
                print(f"[gsnet] {len(req['cloud'])} pts -> {len(rows)} grasps "
                      f"in {1000 * (time.time() - t0):.0f} ms", flush=True)
                protocol.send_msg(conn, grasps=rows)
            except Exception as e:  # report to the client instead of dying
                traceback.print_exc()
                try:
                    protocol.send_msg(conn, error=np.array(f"{type(e).__name__}: {e}"))
                except OSError:
                    pass


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--gsnet-root", default=None, help="default: $GSNET_ROOT or <workspace>/third_party/graspness")
    ap.add_argument("--checkpoint", default="np15000_graspness1e-1_bs4_lr1e-3_viewres_dataaug_fps_14D_epoch10.tar")
    ap.add_argument("--seed-feat-dim", type=int, default=512)
    ap.add_argument("--voxel-size", type=float, default=0.005)
    ap.add_argument("--device", default=None, help="e.g. cuda:0 or cpu (default: cuda if available)")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=50051)
    ap.add_argument("--mock", action="store_true", help="serve fake top-down grasps (no GSNet needed)")
    a = ap.parse_args()
    model = Mock() if a.mock else GSNet(a.gsnet_root or graspness_root(), a.checkpoint, a.seed_feat_dim, a.voxel_size, a.device)
    serve(model, a.host, a.port)


if __name__ == "__main__":
    main()
