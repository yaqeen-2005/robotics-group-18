import socket
import threading

import numpy as np
import pytest

from gsnet_grasp import geometry as g
from gsnet_grasp import protocol
from gsnet_grasp.backends import RemoteBackend, mock_grasps


def test_depth_to_cloud_principal_point_and_offset():
    d = np.zeros((4, 6), np.uint16)
    d[2, 3] = 500   # at (cx, cy)
    d[2, 5] = 1000
    c = g.depth_to_cloud(d, fx=100.0, fy=100.0, cx=3.0, cy=2.0, depth_scale=1000.0)
    assert c.shape == (4, 6, 3)
    np.testing.assert_allclose(c[2, 3], [0.0, 0.0, 0.5])
    np.testing.assert_allclose(c[2, 5], [0.02, 0.0, 1.0])  # (5-3)*1/100
    assert c[0, 0, 2] == 0


def test_workspace_mask_roi_depth_and_image():
    z = np.full((10, 10), 0.5, np.float32)
    z[0, 0] = 0.0
    z[5, 5] = 2.0
    m = g.workspace_mask(z, roi=(0, 0, 6, 6), z_min=0.1, z_max=1.0)
    assert not m[0, 0] and not m[5, 5] and m[1, 1] and not m[8, 8]
    img = np.zeros((10, 10), bool)
    img[1, 1] = True
    assert g.workspace_mask(z, mask_image=img).sum() == 1
    assert g.workspace_mask(z, roi=(-1, -1, -1, -1)).sum() == 99  # only the z=0 pixel is dropped
    with pytest.raises(ValueError):
        g.workspace_mask(z, mask_image=np.ones((3, 3), bool))


def test_sample_points_counts():
    pts = np.arange(30, dtype=np.float32).reshape(10, 3)
    assert g.sample_points(pts, 5).shape == (5, 3)
    s = g.sample_points(pts, 25)
    assert s.shape == (25, 3)
    assert {tuple(r) for r in s} == {tuple(r) for r in pts}  # every original point kept
    with pytest.raises(ValueError):
        g.sample_points(pts[:0], 5)


def test_grasp_to_tool_frame_axes():
    # mock grasp: approach along camera +Z, closing along camera +X
    rows = mock_grasps(np.array([[0.1, 0.2, 0.5]]), max_grasps=1)
    poses, w, d, s = g.grasp_rows_to_tool_poses(rows, approach_offset=0.01)
    T = poses[0]
    np.testing.assert_allclose(T[:3, 2], [0, 0, 1], atol=1e-9)   # tool Z = approach
    np.testing.assert_allclose(T[:3, 1], [1, 0, 0], atol=1e-9)   # tool Y = closing
    np.testing.assert_allclose(np.linalg.det(T[:3, :3]), 1.0)
    np.testing.assert_allclose(T[:3, 3], [0.1, 0.2, 0.5 + 0.02 + 0.01])
    assert w[0] == pytest.approx(0.05) and s[0] == pytest.approx(1.0)


def test_quaternion_round_trip():
    rng = np.random.default_rng(0)
    for _ in range(200):
        q = rng.normal(size=4)
        q /= np.linalg.norm(q)
        q = q if q[3] >= 0 else -q
        R = g.quat_to_matrix(*q)
        np.testing.assert_allclose(R @ R.T, np.eye(3), atol=1e-9)
        np.testing.assert_allclose(g.matrix_to_quat(R), q, atol=1e-9)


def test_mock_grasps_separation_and_order():
    cloud = np.array([[0, 0, 0.30], [0, 0, 0.301], [0.1, 0, 0.35], [0.2, 0, 0.6]])
    rows = mock_grasps(cloud, max_grasps=5, min_separation=0.03)
    assert len(rows) == 3                          # the 1 mm duplicate is dropped
    assert np.all(np.diff(rows[:, 0]) < 0)         # best first
    assert rows[0, 15] == pytest.approx(0.32)      # nearest point first (+depth)


def test_protocol_round_trip_over_socket():
    srv = socket.socket()
    srv.bind(("127.0.0.1", 0))
    srv.listen(1)
    port = srv.getsockname()[1]

    def serve():
        conn, _ = srv.accept()
        with conn:
            req = protocol.recv_msg(conn)
            protocol.send_msg(conn, grasps=mock_grasps(req["cloud"], int(req["max_grasps"])))

    t = threading.Thread(target=serve, daemon=True)
    t.start()
    cloud = np.random.default_rng(1).uniform(0, 1, (2000, 3)).astype(np.float32)
    rows = RemoteBackend(port=port, timeout=5).detect(cloud, max_grasps=4)
    t.join(2)
    srv.close()
    assert rows.shape == (4, 17)


def test_protocol_rejects_pickles():
    data = protocol.pack(a=np.array([1, 2]))[8:]
    assert protocol.unpack(data)["a"].tolist() == [1, 2]
    obj = protocol.pack(o=np.array([{"x": 1}], dtype=object))[8:]
    with pytest.raises(ValueError):
        protocol.unpack(obj)["o"]
