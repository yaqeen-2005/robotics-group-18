"""Publish a recorded depth PNG + intrinsics in a loop (test without a camera).

Defaults match GSNet's doc/example_data (RealSense, 1280x720, depth in mm).
"""
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image


class DepthReplay(Node):
    def __init__(self):
        super().__init__("depth_replay")
        P = self.declare_parameter
        P("depth_png", "")
        P("frame_id", "camera_color_optical_frame")
        P("fx", 631.54864502)
        P("fy", 631.20751953)
        P("cx", 638.43517329)
        P("cy", 366.49904066)
        P("rate", 5.0)
        P("depth_topic", "/camera/camera/aligned_depth_to_color/image_raw")
        P("camera_info_topic", "/camera/camera/aligned_depth_to_color/camera_info")
        gp = lambda n: self.get_parameter(n).value  # noqa: E731
        from PIL import Image as PILImage
        depth = np.array(PILImage.open(gp("depth_png")))
        if depth.ndim != 2:
            raise ValueError("depth_png must be single-channel")
        depth = np.clip(depth, 0, 65535).astype(np.uint16)
        h, w = depth.shape

        self.img = Image(height=h, width=w, encoding="16UC1", is_bigendian=0, step=w * 2)
        self.img.data = depth.astype("<u2").tobytes()
        self.info = CameraInfo(height=h, width=w, distortion_model="plumb_bob")
        self.info.d = [0.0] * 5
        self.info.k = [gp("fx"), 0.0, gp("cx"), 0.0, gp("fy"), gp("cy"), 0.0, 0.0, 1.0]
        self.info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        self.info.p = [gp("fx"), 0.0, gp("cx"), 0.0, 0.0, gp("fy"), gp("cy"), 0.0, 0.0, 0.0, 1.0, 0.0]
        for m in (self.img, self.info):
            m.header.frame_id = gp("frame_id")
        self.img_pub = self.create_publisher(Image, gp("depth_topic"), qos_profile_sensor_data)
        self.info_pub = self.create_publisher(CameraInfo, gp("camera_info_topic"), qos_profile_sensor_data)
        self.create_timer(1.0 / gp("rate"), self._tick)
        self.get_logger().info(f"replaying {gp('depth_png')} ({w}x{h}) at {gp('rate')} Hz")

    def _tick(self):
        stamp = self.get_clock().now().to_msg()
        self.img.header.stamp = stamp
        self.info.header.stamp = stamp
        self.img_pub.publish(self.img)
        self.info_pub.publish(self.info)


def main():
    rclpy.init()
    n = DepthReplay()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()
