"""Serve Nav2 path requests with Yi's A* (ros2_ws/src/navigation/astar).

Nav2 planner plugins must be C++, but the behaviour tree's ComputePathToPose
node can call any action server by name. This node is that server: it turns
the live global costmap into the grid and cell attributes Yi's
``plan_path(grid, start, goal, attributes, weights)`` expects, plans, and
returns a nav_msgs/Path.

    ros2 launch g18_nav2 nav2.launch.py planner:=astar     # starts this node and the A* behaviour tree

Unknown cells and obstacles are inflated by the enclosing cargo radius.
Every smoothed segment must stay in the resulting known-free grid.
"""
import math
import os
import sys
import time
from pathlib import Path as FsPath

import numpy as np
import rclpy
from geometry_msgs.msg import PolygonStamped, PoseStamped
from nav2_msgs.action import ComputePathToPose
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.action import ActionServer
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from scipy import ndimage
from tf2_ros import Buffer, TransformListener


def find_navigation_dir(override=''):
    """Locate Yi's navigation folder (it is plain Python, not a ROS package)."""
    candidates = [override, os.environ.get('G18_NAVIGATION', '')]
    for parent in FsPath(os.path.realpath(__file__)).parents:   # works with --symlink-install
        candidates.append(str(parent / 'ros2_ws' / 'src' / 'navigation'))
        candidates.append(str(parent / 'navigation'))
    for c in candidates:
        if c and (FsPath(c) / 'astar' / 'a_star.py').is_file():
            return c
    raise RuntimeError('Cannot find ros2_ws/src/navigation (Yi\'s A*); '
                       'set -p navigation_path:=... or G18_NAVIGATION')


class NoPathInWindow(RuntimeError):
    pass


def yaw_quaternion(yaw):
    return math.sin(yaw / 2.0), math.cos(yaw / 2.0)


class AStarPlanner(Node):
    def __init__(self):
        super().__init__('astar_planner')
        self.cell = self.declare_parameter('cell_size', 0.2).value             # m per A* cell
        self.margin = self.declare_parameter('crop_margin', 12.0).value        # m around start/goal
        self.padding = self.declare_parameter('clearance_padding', .05).value
        nav_dir = find_navigation_dir(self.declare_parameter('navigation_path', '').value)
        sys.path.insert(0, nav_dir)
        from astar.a_star import plan_path                     # noqa: E402  (Yi's code)
        from common.cell_attributes import CellAttributeMap    # noqa: E402
        from common.clearance import shortcut
        self.shortcut = shortcut
        self.plan_path, self.CellAttributeMap = plan_path, CellAttributeMap
        self.get_logger().info(f"Using Yi's A* from {nav_dir}")

        self.costmap = None
        self.corner_radius = math.hypot(.56,.47)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, '/global_costmap/costmap', self.on_costmap, latched)
        self.create_subscription(PolygonStamped, '/global_costmap/published_footprint',
                                 self.on_footprint, 10)
        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.path_pub = self.create_publisher(Path, '/astar/plan', 1)
        ActionServer(self, ComputePathToPose, 'astar/compute_path_to_pose', self.execute,
                     callback_group=ReentrantCallbackGroup())

    # ---------------------------------------------------------------- inputs
    def on_costmap(self, msg):
        self.costmap = msg

    def on_footprint(self, msg):
        # published_footprint is the padded outline in the map frame, in the order
        # cargo_manager and the params give it: front-left, front-right, rear-right,
        # rear-left. The first edge is therefore the width across the robot. (Not
        # the shorter side: a wide pallet is wider than it is long.)
        pts = np.array([[p.x, p.y] for p in msg.polygon.points])
        if len(pts) != 4:
            return
        width = float(np.linalg.norm(pts[1] - pts[0]))
        length = float(np.linalg.norm(pts[2] - pts[1]))
        # ROS adds padding along both axes. The axle is 2 cm behind the body centre.
        self.corner_radius = math.hypot(max(0.,width/2-.05), max(0.,length/2-.05)+.02)

    # ---------------------------------------------------------------- planning
    def robot_pose(self):
        t = self.tf.lookup_transform('map', 'base_link', rclpy.time.Time())
        return t.transform.translation.x, t.transform.translation.y

    def execute(self, handle):
        t0 = time.monotonic()
        req = handle.request
        result = ComputePathToPose.Result()
        try:
            if self.costmap is None:
                raise RuntimeError('no global costmap yet')
            sx, sy = ((req.start.pose.position.x, req.start.pose.position.y)
                      if req.use_start else self.robot_pose())
            gx, gy = req.goal.pose.position.x, req.goal.pose.position.y
            # Plan in a small window first (fast); if the way round is longer than
            # the window (e.g. a wide pallet must use a door 12 m away), widen it.
            for margin in (self.margin, 30.0, 1000.0):
                try:
                    path = self.plan(sx, sy, gx, gy, req.goal, margin)
                    break
                except NoPathInWindow:
                    if margin == 1000.0:
                        raise
        except Exception as e:  # report to the behaviour tree instead of crashing
            self.get_logger().warn(f'A* failed: {e}')
            handle.abort()
            result.error_code = ComputePathToPose.Result.NO_VALID_PATH
            return result
        result.path = path
        result.planning_time.sec, result.planning_time.nanosec = divmod(int((time.monotonic() - t0) * 1e9), 10**9)
        self.path_pub.publish(path)
        handle.succeed()
        return result

    def plan(self, sx, sy, gx, gy, goal_pose, margin):
        cm = self.costmap
        res, ox, oy = cm.info.resolution, cm.info.origin.position.x, cm.info.origin.position.y
        full = np.array(cm.data, dtype=np.int16).reshape(cm.info.height, cm.info.width)

        # Crop a window around start and goal, in costmap cells.
        lo_x = int((min(sx, gx) - margin - ox) / res)
        hi_x = int((max(sx, gx) + margin - ox) / res)
        lo_y = int((min(sy, gy) - margin - oy) / res)
        hi_y = int((max(sy, gy) + margin - oy) / res)
        lo_x, lo_y = max(lo_x, 0), max(lo_y, 0)
        hi_x, hi_y = min(hi_x, cm.info.width), min(hi_y, cm.info.height)
        win = full[lo_y:hi_y, lo_x:hi_x]

        # Every fine cell in a coarse planning cell must have been observed.
        k = max(1, int(round(self.cell / res)))
        h, w = win.shape[0] // k, win.shape[1] // k
        if not h or not w:
            raise NoPathInWindow('No observed map cells in search window')
        win = win[:h * k, :w * k]
        blocks = win.reshape(h, k, w, k).swapaxes(1, 2).reshape(h, w, k * k)
        unknown = (blocks < 0).any(axis=2)
        cost = blocks.max(axis=2).clip(min=0)
        lethal = cost >= 100
        cell = res * k

        clearance = self.corner_radius + self.padding
        padded_free = np.pad(~(lethal | unknown), 1, constant_values=False)
        dist = ndimage.distance_transform_edt(padded_free)[1:-1,1:-1] * cell
        blocked = dist < clearance + cell / math.sqrt(2)

        def to_cell(x, y):
            return math.floor(((x-ox)/res-lo_x)/k), math.floor(((y-oy)/res-lo_y)/k)

        start, goal = to_cell(sx,sy), to_cell(gx,gy)
        if any(not (0 <= x < w and 0 <= y < h) or blocked[y,x] for x,y in (start,goal)):
            raise NoPathInWindow('Start or goal has insufficient known clearance')
        grid = np.where(blocked, 100, 0).astype(int).tolist()
        confidence = np.where(unknown, 0.0, 1.0)
        blockage = np.where(blocked | unknown, 0.0, cost / 100.0)
        values = np.stack([confidence, blockage, np.zeros_like(blockage), np.zeros_like(blockage)],
                          axis=2).tolist()
        attributes = self.CellAttributeMap(w, h, values)

        t0 = time.monotonic()
        cells = self.plan_path(grid, start, goal, attributes)
        if not cells:
            raise NoPathInWindow(f'no path within {margin:.0f} m of start and goal')
        self.get_logger().info(f'A*: {len(cells)} cells on a {w}x{h} grid in '
                               f'{time.monotonic() - t0:.2f} s (clearance {clearance:.2f} m, '
                               f'corner radius {self.corner_radius:.2f} m)')
        cells = self.shortcut(cells, ~blocked)
        return self.to_path(cells, ox + lo_x * res, oy + lo_y * res, cell, goal_pose)

    def to_path(self, cells, x0, y0, cell, goal_pose):
        # Cells are now the waypoints of straight segments; resample every 0.1 m so
        # the controller gets a dense path, and end exactly at the goal.
        corners = [(x0 + (c[0] + 0.5) * cell, y0 + (c[1] + 0.5) * cell) for c in cells]
        corners.append((goal_pose.pose.position.x, goal_pose.pose.position.y))

        path = Path()
        path.header.frame_id = 'map'
        path.header.stamp = self.get_clock().now().to_msg()
        for (ax, ay), (bx, by) in zip(corners, corners[1:]):
            seg = math.hypot(bx - ax, by - ay)
            yaw = math.atan2(by - ay, bx - ax)
            for i in range(max(int(seg / 0.1), 1)):
                ps = PoseStamped()
                ps.header = path.header
                ps.pose.position.x = ax + (bx - ax) * i * 0.1 / max(seg, 1e-9)
                ps.pose.position.y = ay + (by - ay) * i * 0.1 / max(seg, 1e-9)
                ps.pose.orientation.z, ps.pose.orientation.w = yaw_quaternion(yaw)
                path.poses.append(ps)
        end = PoseStamped()
        end.header = path.header
        end.pose = goal_pose.pose
        path.poses.append(end)
        return path


def main():
    rclpy.init()
    node = AStarPlanner()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
