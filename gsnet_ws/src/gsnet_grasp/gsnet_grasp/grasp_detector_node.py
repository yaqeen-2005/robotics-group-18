"""ROS 2 front end for GSNet 6-DoF grasp detection.

Subscribes:  depth image (16UC1 mm or 32FC1 m, aligned to camera_info) + camera_info
Service:     ~/detect_grasps (gsnet_grasp_interfaces/srv/DetectGrasps)
Publishes:   ~/grasps (geometry_msgs/PoseArray), ~/grasp_markers (visualization_msgs/MarkerArray)

Inference runs in a separate process (server/gsnet_server.py) so this node only
needs numpy; backend:=mock gives fake top-down grasps for plumbing tests.
"""
import threading
import time

import numpy as np
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time

from geometry_msgs.msg import Pose, PoseArray, PoseStamped, Point
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray
from tf2_ros import Buffer, TransformException, TransformListener

from gsnet_grasp_interfaces.msg import Grasp
from gsnet_grasp_interfaces.srv import DetectGrasps

from . import geometry as g
from .backends import MockBackend, RemoteBackend


def depth_msg_to_array(msg: Image):
    """Decode a depth Image without cv_bridge. Returns (HxW array, raw units per metre)."""
    if msg.encoding in ("16UC1", "mono16"):
        dtype, scale = np.uint16, 1000.0
    elif msg.encoding == "32FC1":
        dtype, scale = np.float32, 1.0
    else:
        raise ValueError(f"unsupported depth encoding '{msg.encoding}' (need 16UC1 or 32FC1)")
    dt = np.dtype(dtype).newbyteorder(">" if msg.is_bigendian else "<")
    row = np.frombuffer(bytes(msg.data), dtype=np.uint8).reshape(msg.height, msg.step)
    arr = row[:, : msg.width * dt.itemsize].copy().view(dt).reshape(msg.height, msg.width)
    return arr.astype(dtype), scale


def matrix_to_pose(T) -> Pose:
    p = Pose()
    p.position.x, p.position.y, p.position.z = (float(v) for v in T[:3, 3])
    q = g.matrix_to_quat(T[:3, :3])
    p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = (float(v) for v in q)
    return p


class GraspDetector(Node):
    def __init__(self):
        super().__init__("grasp_detector")
        P = self.declare_parameter
        P("depth_topic", "/camera/camera/aligned_depth_to_color/image_raw")
        P("camera_info_topic", "/camera/camera/aligned_depth_to_color/camera_info")
        P("backend", "remote")                 # remote | mock
        P("server_host", "127.0.0.1")
        P("server_port", 50051)
        P("server_timeout", 30.0)
        P("num_point", 15000)                  # GSNet was trained with 15000 points
        P("roi", [-1, -1, -1, -1])             # u_min v_min u_max v_max; all -1 = full image
        P("mask_image", "")                    # optional mask png (white = keep)
        P("z_min", 0.1)
        P("z_max", 1.2)
        P("depth_scale", 0.0)                  # raw units per metre; 0 = from encoding
        P("max_grasps", 10)
        P("collision_thresh", 0.01)            # <= 0 disables collision filtering on the server
        P("voxel_size_cd", 0.01)
        P("approach_offset", 0.0)              # shift TCP along approach [m]
        P("max_width", 0.0)                    # drop grasps wider than the gripper [m]; 0 = off
        P("target_frame", "")                  # e.g. base_link; empty = camera frame
        P("workspace_min", [-1e9, -1e9, -1e9]) # grasp position box in target_frame
        P("workspace_max", [1e9, 1e9, 1e9])
        P("max_frame_age", 2.0)                # s; reject stale depth frames
        P("continuous_rate", 0.0)              # Hz; >0 = also detect periodically
        P("seed", -1)                          # >=0 for reproducible point sampling

        gp = lambda n: self.get_parameter(n).value  # noqa: E731
        self.gp = gp
        backend = gp("backend")
        if backend == "mock":
            self.backend = MockBackend()
            self.get_logger().warn("backend=mock: fake top-down grasps, NOT GSNet")
        elif backend == "remote":
            self.backend = RemoteBackend(gp("server_host"), gp("server_port"), gp("server_timeout"))
        else:
            raise ValueError(f"unknown backend '{backend}'")
        seed = gp("seed")
        self.rng = np.random.default_rng(None if seed < 0 else seed)
        self.mask_img = None
        if gp("mask_image"):
            from PIL import Image as PILImage
            self.mask_img = np.array(PILImage.open(gp("mask_image"))).astype(bool)
            if self.mask_img.ndim == 3:
                self.mask_img = self.mask_img[..., 0]

        self.lock = threading.Lock()
        self.depth_msg = None
        self.info_msg = None
        self.infer_lock = threading.Lock()

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        sensors = ReentrantCallbackGroup()
        self.create_subscription(Image, gp("depth_topic"), self._on_depth, qos_profile_sensor_data,
                                 callback_group=sensors)
        self.create_subscription(CameraInfo, gp("camera_info_topic"), self._on_info, qos_profile_sensor_data,
                                 callback_group=sensors)
        self.pose_pub = self.create_publisher(PoseArray, "~/grasps", 10)
        self.marker_pub = self.create_publisher(MarkerArray, "~/grasp_markers", 10)
        work = MutuallyExclusiveCallbackGroup()
        self.create_service(DetectGrasps, "~/detect_grasps", self._on_detect, callback_group=work)
        if gp("continuous_rate") > 0:
            self.create_timer(1.0 / gp("continuous_rate"), self._on_timer, callback_group=work)
        self.get_logger().info(
            f"grasp_detector ready: backend={backend}, depth={gp('depth_topic')}, "
            f"target_frame='{gp('target_frame') or '<camera>'}'")

    # ---------------------------------------------------------------- inputs
    def _on_depth(self, msg):
        with self.lock:
            self.depth_msg = msg

    def _on_info(self, msg):
        with self.lock:
            self.info_msg = msg

    # ------------------------------------------------------------- detection
    def detect(self, max_grasps):
        """Returns (list[Grasp], message). Raises RuntimeError with a readable reason."""
        with self.lock:
            depth_msg, info = self.depth_msg, self.info_msg
        if depth_msg is None or info is None:
            raise RuntimeError("no depth image / camera_info received yet")
        age = (self.get_clock().now() - Time.from_msg(depth_msg.header.stamp)).nanoseconds * 1e-9
        if self.gp("max_frame_age") > 0 and age > self.gp("max_frame_age"):
            raise RuntimeError(f"latest depth frame is {age:.1f}s old (max_frame_age={self.gp('max_frame_age')})")
        if (info.width, info.height) != (depth_msg.width, depth_msg.height):
            raise RuntimeError(f"camera_info {info.width}x{info.height} != depth "
                               f"{depth_msg.width}x{depth_msg.height}; use the aligned depth topic")

        depth, enc_scale = depth_msg_to_array(depth_msg)
        scale = self.gp("depth_scale") or enc_scale
        K = np.array(info.k).reshape(3, 3)
        cloud = g.depth_to_cloud(depth, K[0, 0], K[1, 1], K[0, 2], K[1, 2], scale)
        mask = g.workspace_mask(cloud[..., 2], roi=list(self.gp("roi")), z_min=self.gp("z_min"),
                                z_max=self.gp("z_max"), mask_image=self.mask_img)
        pts = cloud[mask]
        if len(pts) < 100:
            raise RuntimeError(f"only {len(pts)} valid points in the workspace (check roi / z_min / z_max)")
        sampled = g.sample_points(pts, self.gp("num_point"), self.rng).astype(np.float32)

        t0 = time.time()
        rows = self.backend.detect(sampled, max_grasps=max_grasps * 5,
                                   collision_thresh=self.gp("collision_thresh"),
                                   voxel_size_cd=self.gp("voxel_size_cd"))
        infer_ms = 1000 * (time.time() - t0)
        if len(rows) == 0:
            return [], f"{len(pts)} pts, backend returned no grasps ({infer_ms:.0f} ms)"
        rows = rows[np.argsort(-rows[:, 0])]
        poses, widths, depths, scores = g.grasp_rows_to_tool_poses(rows, self.gp("approach_offset"))

        cam_frame = info.header.frame_id or depth_msg.header.frame_id
        frame = self.gp("target_frame") or cam_frame
        if frame != cam_frame:
            try:
                tf = self.tf_buffer.lookup_transform(frame, cam_frame, Time(), timeout=Duration(seconds=1.0))
            except TransformException as e:
                raise RuntimeError(f"TF {cam_frame} -> {frame} unavailable: {e}")
            tr, q = tf.transform.translation, tf.transform.rotation
            T = g.transform_to_matrix(tr.x, tr.y, tr.z, q.x, q.y, q.z, q.w)
            poses = T @ poses
        keep = g.in_box(poses[:, :3, 3], self.gp("workspace_min"), self.gp("workspace_max"))
        n_box = int((~keep).sum())
        n_wide = 0
        if self.gp("max_width") > 0:
            too_wide = widths > self.gp("max_width")
            n_wide = int((too_wide & keep).sum())
            keep &= ~too_wide

        stamp = self.get_clock().now().to_msg()
        grasps = []
        for i in np.nonzero(keep)[0][:max_grasps]:
            gr = Grasp()
            gr.pose = PoseStamped()
            gr.pose.header.frame_id = frame
            gr.pose.header.stamp = stamp
            gr.pose.pose = matrix_to_pose(poses[i])
            gr.width, gr.depth, gr.score = float(widths[i]), float(depths[i]), float(scores[i])
            grasps.append(gr)
        self._publish(grasps, frame, stamp)
        msg = (f"{len(grasps)} grasps from {len(pts)} pts in {infer_ms:.0f} ms"
               + (f", {n_box} outside workspace box" if n_box else "")
               + (f", {n_wide} wider than max_width" if n_wide else ""))
        return grasps, msg

    def _on_detect(self, req, resp):
        n = req.max_grasps if req.max_grasps > 0 else self.gp("max_grasps")
        try:
            with self.infer_lock:
                resp.grasps, resp.message = self.detect(n)
            resp.success = len(resp.grasps) > 0
        except Exception as e:  # report, don't crash the node
            resp.success, resp.message, resp.grasps = False, f"{type(e).__name__}: {e}", []
        (self.get_logger().info if resp.success else self.get_logger().warn)(f"detect_grasps: {resp.message}")
        return resp

    def _on_timer(self):
        if not self.infer_lock.acquire(blocking=False):
            return
        try:
            _, m = self.detect(self.gp("max_grasps"))
            self.get_logger().info(m, throttle_duration_sec=5.0)
        except Exception as e:
            self.get_logger().warn(f"continuous detection: {e}", throttle_duration_sec=5.0)
        finally:
            self.infer_lock.release()

    # ---------------------------------------------------------------- output
    def _publish(self, grasps, frame, stamp):
        pa = PoseArray()
        pa.header.frame_id, pa.header.stamp = frame, stamp
        pa.poses = [gr.pose.pose for gr in grasps]
        self.pose_pub.publish(pa)

        ma = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        ma.markers.append(clear)
        for k, gr in enumerate(grasps):
            m = Marker()
            m.header.frame_id, m.header.stamp = frame, stamp
            m.ns, m.id, m.type, m.action = "grasps", k, Marker.LINE_LIST, Marker.ADD
            m.pose = gr.pose.pose
            m.scale.x = 0.004 if k == 0 else 0.002
            m.color = ColorRGBA(r=0.1, g=0.9, b=0.2, a=1.0) if k == 0 else ColorRGBA(r=0.9, g=0.3, b=0.2, a=0.6)
            w, d, b = gr.width / 2.0, max(gr.depth, 0.01), 0.02
            # gripper sketch in tool frame: Z = approach, Y = closing
            segs = [((0, -w, -b), (0, w, -b)),          # palm
                    ((0, -w, -b), (0, -w, d)),          # finger 1
                    ((0, w, -b), (0, w, d)),            # finger 2
                    ((0, 0, -b), (0, 0, -b - 0.05))]    # approach stem
            for a, c in segs:
                m.points += [Point(x=float(a[0]), y=float(a[1]), z=float(a[2])),
                             Point(x=float(c[0]), y=float(c[1]), z=float(c[2]))]
            ma.markers.append(m)
        self.marker_pub.publish(ma)


def main():
    rclpy.init()
    node = GraspDetector()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
