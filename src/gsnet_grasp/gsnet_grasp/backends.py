"""Grasp inference backends. Both return GraspNet rows (Nx17, camera frame)."""
import numpy as np

from . import protocol
from .geometry import GRASP_ROW


def mock_grasps(cloud, max_grasps=10, min_separation=0.03, width=0.05, depth=0.02):
    """Plumbing-test stand-in for GSNet: top-down grasps on the points nearest the camera.

    NOT a grasp detector. Approach = camera +Z (looking into the scene), closing = camera +X.
    """
    cloud = np.asarray(cloud, dtype=np.float64)
    order = np.argsort(cloud[:, 2])
    picked = []
    for i in order:
        p = cloud[i]
        if all(np.linalg.norm(p - q) >= min_separation for q in picked):
            picked.append(p)
            if len(picked) >= max_grasps:
                break
    # columns: approach x=(0,0,1), closing y=(1,0,0), z = x cross y = (0,1,0)
    R = np.array([[0.0, 1.0, 0.0],
                  [0.0, 0.0, 1.0],
                  [1.0, 0.0, 0.0]])
    rows = np.zeros((len(picked), GRASP_ROW), dtype=np.float32)
    for k, p in enumerate(picked):
        rows[k, 0] = 1.0 - 0.05 * k        # score
        rows[k, 1] = width
        rows[k, 2] = 0.02                  # height
        rows[k, 3] = depth
        rows[k, 4:13] = R.reshape(-1)
        rows[k, 13:16] = p + np.array([0.0, 0.0, depth])
        rows[k, 16] = -1
    return rows


class MockBackend:
    name = "mock"

    def detect(self, cloud, max_grasps, **_):
        return mock_grasps(cloud, max_grasps=max_grasps)


class RemoteBackend:
    """Sends the sampled cloud to gsnet_server.py and returns its grasps."""
    name = "remote"

    def __init__(self, host="127.0.0.1", port=50051, timeout=30.0):
        self.host, self.port, self.timeout = host, port, timeout

    def detect(self, cloud, max_grasps, collision_thresh=0.01, voxel_size_cd=0.01):
        resp = protocol.request(
            self.host, self.port, self.timeout,
            cloud=np.asarray(cloud, dtype=np.float32),
            max_grasps=np.int32(max_grasps),
            collision_thresh=np.float32(collision_thresh),
            voxel_size_cd=np.float32(voxel_size_cd),
        )
        if "error" in resp:
            raise RuntimeError(f"GSNet server: {resp['error']}")
        return resp["grasps"].reshape(-1, GRASP_ROW)
