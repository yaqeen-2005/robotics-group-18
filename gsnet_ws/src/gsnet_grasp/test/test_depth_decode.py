import numpy as np
import pytest

pytest.importorskip("rclpy")
pytest.importorskip("gsnet_grasp_interfaces")
from sensor_msgs.msg import Image  # noqa: E402

from gsnet_grasp.grasp_detector_node import depth_msg_to_array, matrix_to_pose  # noqa: E402
from gsnet_grasp import geometry as g  # noqa: E402


def _img(arr, enc, big=False, pad=0):
    h, w = arr.shape
    dt = arr.dtype.newbyteorder(">" if big else "<")
    rows = [np.ascontiguousarray(r.astype(dt)).tobytes() + b"\0" * pad for r in arr]
    return Image(height=h, width=w, encoding=enc, is_bigendian=int(big),
                 step=w * arr.dtype.itemsize + pad, data=b"".join(rows))


def test_16uc1_with_row_padding_and_scale():
    d = np.array([[0, 500, 1000], [65535, 1, 2]], np.uint16)
    out, scale = depth_msg_to_array(_img(d, "16UC1", pad=2))
    assert scale == 1000.0 and out.dtype == np.uint16
    np.testing.assert_array_equal(out, d)


def test_32fc1_big_endian():
    d = np.array([[0.5, np.nan], [1.25, 0.0]], np.float32)
    out, scale = depth_msg_to_array(_img(d, "32FC1", big=True))
    assert scale == 1.0
    np.testing.assert_array_equal(np.nan_to_num(out), np.nan_to_num(d))


def test_unsupported_encoding():
    with pytest.raises(ValueError):
        depth_msg_to_array(_img(np.zeros((2, 2), np.uint8), "mono8"))


def test_matrix_to_pose_round_trip():
    T = np.eye(4)
    T[:3, :3] = g.quat_to_matrix(0.1, -0.3, 0.5, 0.8)
    T[:3, 3] = [0.1, 0.2, 0.3]
    p = matrix_to_pose(T)
    R = g.quat_to_matrix(p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w)
    np.testing.assert_allclose(R, T[:3, :3], atol=1e-9)
    assert (p.position.x, p.position.y, p.position.z) == pytest.approx((0.1, 0.2, 0.3))
