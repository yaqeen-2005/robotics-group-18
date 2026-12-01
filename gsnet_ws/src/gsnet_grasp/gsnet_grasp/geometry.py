"""Pure-numpy geometry helpers shared by the ROS node and the GSNet server.

GraspNet / graspnetAPI conventions (see graspnetAPI/grasp.py):
  * a grasp row is 17 floats:
      [score, width, height, depth, R(9, row-major), t(3), object_id]
  * the rotation's columns are the gripper axes in the camera frame:
      x = approach direction, y = finger closing direction, z = x cross y
  * t is the grasp center; the fingertips sit roughly `depth` ahead of it along x.

MoveIt tool frames (Panda hand TCP, most UR + Robotiq setups) use
  +Z = approach, +Y = closing, so  R_tool = R_grasp @ ROT_Y_90.
This is the same correction the original grasp_real.py applied
(`rot_y_0point5pi`).
"""
import numpy as np

GRASP_ROW = 17
ROT_Y_90 = np.array([[0.0, 0.0, 1.0],
                     [0.0, 1.0, 0.0],
                     [-1.0, 0.0, 0.0]])


def depth_to_cloud(depth, fx, fy, cx, cy, depth_scale):
    """Back-project a depth image into an organized HxWx3 cloud (metres).

    depth_scale: raw units per metre (1000 for 16UC1 millimetres, 1 for 32FC1).
    Invalid (zero / NaN) pixels get z = 0.
    """
    depth = np.asarray(depth, dtype=np.float32)
    h, w = depth.shape
    z = np.nan_to_num(depth, nan=0.0) / float(depth_scale)
    u, v = np.meshgrid(np.arange(w, dtype=np.float32), np.arange(h, dtype=np.float32))
    x = (u - cx) * z / fx
    y = (v - cy) * z / fy
    return np.stack([x, y, z], axis=-1)


def workspace_mask(depth_m, roi=None, z_min=0.0, z_max=np.inf, mask_image=None):
    """Boolean HxW mask of pixels to keep.

    roi: (u_min, v_min, u_max, v_max) inclusive pixel box, or None / all <0 for the whole image.
    mask_image: optional HxW bool array (e.g. GraspNet's workspace_mask.png).
    """
    m = (depth_m > z_min) & (depth_m < z_max) & np.isfinite(depth_m)
    if roi is not None and min(roi) >= 0:
        u0, v0, u1, v1 = [int(r) for r in roi]
        box = np.zeros_like(m)
        box[v0:v1 + 1, u0:u1 + 1] = True
        m &= box
    if mask_image is not None:
        if mask_image.shape != m.shape:
            raise ValueError(f"mask image {mask_image.shape} != depth {m.shape}")
        m &= mask_image.astype(bool)
    return m


def sample_points(points, num_point, rng=None):
    """Pick exactly num_point rows (sampling with replacement only if there are too few)."""
    rng = np.random.default_rng() if rng is None else rng
    n = len(points)
    if n == 0:
        raise ValueError("no valid points in the workspace")
    if n >= num_point:
        idx = rng.choice(n, num_point, replace=False)
    else:
        idx = np.concatenate([np.arange(n), rng.choice(n, num_point - n, replace=True)])
    return points[idx]


def grasp_rows_to_tool_poses(rows, approach_offset=0.0):
    """Convert GraspNet rows to 4x4 tool poses in the *camera* frame.

    approach_offset: metres to move the TCP along the approach axis
    (positive = deeper into the object). Tune it for your gripper's TCP.
    Returns (poses Nx4x4, widths N, depths N, scores N).
    """
    rows = np.asarray(rows, dtype=np.float64).reshape(-1, GRASP_ROW)
    n = len(rows)
    poses = np.tile(np.eye(4), (n, 1, 1))
    R = rows[:, 4:13].reshape(n, 3, 3)
    approach = R[:, :, 0]
    poses[:, :3, :3] = R @ ROT_Y_90
    poses[:, :3, 3] = rows[:, 13:16] + approach * approach_offset
    return poses, rows[:, 1], rows[:, 3], rows[:, 0]


def quat_to_matrix(x, y, z, w):
    n = np.sqrt(x * x + y * y + z * z + w * w)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def matrix_to_quat(R):
    """Rotation matrix -> (x, y, z, w), numerically stable (Shepperd)."""
    R = np.asarray(R, dtype=np.float64)
    t = np.trace(R)
    if t > 0:
        s = np.sqrt(t + 1.0) * 2
        w = 0.25 * s
        x = (R[2, 1] - R[1, 2]) / s
        y = (R[0, 2] - R[2, 0]) / s
        z = (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        w = (R[2, 1] - R[1, 2]) / s
        x = 0.25 * s
        y = (R[0, 1] + R[1, 0]) / s
        z = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        w = (R[0, 2] - R[2, 0]) / s
        x = (R[0, 1] + R[1, 0]) / s
        y = 0.25 * s
        z = (R[1, 2] + R[2, 1]) / s
    else:
        s = np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
        w = (R[1, 0] - R[0, 1]) / s
        x = (R[0, 2] + R[2, 0]) / s
        y = (R[1, 2] + R[2, 1]) / s
        z = 0.25 * s
    q = np.array([x, y, z, w])
    return q if q[3] >= 0 else -q


def transform_to_matrix(tx, ty, tz, qx, qy, qz, qw):
    T = np.eye(4)
    T[:3, :3] = quat_to_matrix(qx, qy, qz, qw)
    T[:3, 3] = [tx, ty, tz]
    return T


def in_box(points, box_min, box_max):
    p = np.asarray(points)
    return np.all((p >= np.asarray(box_min)) & (p <= np.asarray(box_max)), axis=-1)
