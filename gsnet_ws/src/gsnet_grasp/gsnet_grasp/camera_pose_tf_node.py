"""Publish the hand-eye calibration (4x4 base_T_camera, e.g. real/cam_pose/camera_pose.txt
from the original calibrate.py) as a static TF  parent_frame -> camera_frame.

Either give camera_pose_file, or xyz + rpy (radians) parameters.
"""
import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from tf2_ros import StaticTransformBroadcaster

from .geometry import matrix_to_quat


def rpy_to_matrix(r, p, y):
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


class CameraPoseTF(Node):
    def __init__(self):
        super().__init__("camera_pose_tf")
        P = self.declare_parameter
        P("camera_pose_file", "")
        P("xyz", [0.0, 0.0, 0.0])
        P("rpy", [0.0, 0.0, 0.0])
        P("parent_frame", "base_link")
        P("camera_frame", "camera_color_optical_frame")
        gp = lambda n: self.get_parameter(n).value  # noqa: E731
        if gp("camera_pose_file"):
            T = np.loadtxt(gp("camera_pose_file")).reshape(4, 4)
            src = gp("camera_pose_file")
        else:
            T = np.eye(4)
            T[:3, :3] = rpy_to_matrix(*gp("rpy"))
            T[:3, 3] = gp("xyz")
            src = f"xyz={list(gp('xyz'))} rpy={list(gp('rpy'))}"
        R = T[:3, :3]
        if not np.allclose(R @ R.T, np.eye(3), atol=1e-3):
            self.get_logger().warn("rotation is not orthonormal; re-orthonormalizing")
            u, _, vt = np.linalg.svd(R)
            R = u @ vt
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id, t.child_frame_id = gp("parent_frame"), gp("camera_frame")
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = (float(v) for v in T[:3, 3])
        q = matrix_to_quat(R)
        (t.transform.rotation.x, t.transform.rotation.y,
         t.transform.rotation.z, t.transform.rotation.w) = (float(v) for v in q)
        self.br = StaticTransformBroadcaster(self)
        self.br.sendTransform(t)
        self.get_logger().info(f"static TF {gp('parent_frame')} -> {gp('camera_frame')} from {src}")


def main():
    rclpy.init()
    n = CameraPoseTF()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()
