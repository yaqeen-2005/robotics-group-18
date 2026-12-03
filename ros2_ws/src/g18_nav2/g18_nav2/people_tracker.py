"""Track walking people from the LiDAR and keep Nav2 out of where they are going.

    /scan --[cluster, track, predict 0-3 s]--> /people/mask (OccupancyGrid, map frame)
                                           --> /people/filter_info (CostmapFilterInfo)
                                           --> /people/markers (RViz)

The costmaps' second KeepoutFilter ("people_filter") draws the mask:
where a person will be within 0.5 s is lethal, further ahead the cost fades,
so the A* planner (replanning at 1 Hz) bends the path around the predicted
walk instead of the person's current position.  Only tracks that have moved
count (people_detect explains why); standing obstacles are the obstacle
layer's job and collision_monitor stays the last line of defence.

    ros2 run g18_nav2 people_tracker --ros-args -p use_sim_time:=true
"""
import math

import rclpy
from geometry_msgs.msg import Point
from nav2_msgs.msg import CostmapFilterInfo
from nav_msgs.msg import OccupancyGrid
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from g18_nav2.people import Detection, PeopleTracker, predicted_disks
from g18_nav2.people_detect import candidates, rasterize

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class PeopleTrackerNode(Node):
    def __init__(self):
        super().__init__('people_tracker')
        self.frame = self.declare_parameter('frame', 'map').value
        self.horizon = self.declare_parameter('horizon', 3.0).value         # s predicted
        self.resolution = self.declare_parameter('resolution', 0.1).value   # m per mask cell
        self.rate = self.declare_parameter('publish_hz', 5.0).value
        self.tracker = PeopleTracker()
        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.mask_pub = self.create_publisher(OccupancyGrid, '/people/mask', LATCHED)
        self.info_pub = self.create_publisher(CostmapFilterInfo, '/people/filter_info', LATCHED)
        self.marker_pub = self.create_publisher(MarkerArray, '/people/markers', 10)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.last_publish = None
        self.publish_info()
        self.publish_mask([], None)     # the filter waits for a first mask

    def lookup(self, child, stamp):
        """(x, y, yaw) of `child` in the map frame at `stamp`, or latest."""
        for when in (stamp, Time()):
            try:
                t = self.tf.lookup_transform(self.frame, child, when,
                                             timeout=Duration(seconds=0.05)).transform
                return t.translation.x, t.translation.y, yaw_of(t.rotation)
            except TransformException:
                continue
        return None

    def on_scan(self, scan):
        stamp = Time.from_msg(scan.header.stamp)
        pose = self.lookup(scan.header.frame_id, stamp)
        if pose is None:
            return
        sx, sy, syaw = pose
        c, s = math.cos(syaw), math.sin(syaw)
        found = candidates(scan.ranges, scan.angle_min, scan.angle_increment,
                           scan.range_min, scan.range_max)
        dets = [Detection(sx + c * x - s * y, sy + s * x + c * y) for x, y in found]

        reach = min(scan.range_max, 11.0)

        def in_view(x, y):
            dx, dy = x - sx, y - sy
            bearing = math.remainder(math.atan2(dy, dx) - syaw, math.tau)
            return (scan.angle_min <= bearing <= scan.angle_max
                    and math.hypot(dx, dy) <= reach)

        now = stamp.nanoseconds * 1e-9
        self.tracker.update(now, dets, in_view)
        if self.last_publish is not None and now - self.last_publish < 1.0 / self.rate:
            return
        self.last_publish = now
        disks = predicted_disks(self.tracker, horizon=self.horizon)
        robot = self.lookup('base_link', stamp)
        self.publish_mask(disks, robot[:2] if robot else None)
        self.publish_markers(scan.header.stamp)

    def publish_info(self):
        info = CostmapFilterInfo()
        info.header.frame_id = self.frame
        info.header.stamp = self.get_clock().now().to_msg()
        info.type = 0                    # keepout
        info.filter_mask_topic = '/people/mask'
        info.base = 0.0
        info.multiplier = 1.0
        self.info_pub.publish(info)

    def publish_mask(self, disks, robot):
        m = rasterize(disks, self.resolution, robot=robot, horizon=self.horizon)
        grid = OccupancyGrid()
        grid.header.frame_id = self.frame
        grid.header.stamp = self.get_clock().now().to_msg()
        grid.info.resolution = m.resolution
        grid.info.width, grid.info.height = m.width, m.height
        grid.info.origin.position.x, grid.info.origin.position.y = m.origin_x, m.origin_y
        grid.info.origin.orientation.w = 1.0
        grid.data = m.data
        self.mask_pub.publish(grid)

    def publish_markers(self, stamp):
        out = MarkerArray()
        clear = Marker(action=Marker.DELETEALL)
        clear.header.frame_id = self.frame
        out.markers.append(clear)
        for track in self.tracker.movers:
            body = Marker(type=Marker.CYLINDER, ns='people', id=track.id)
            body.header.frame_id, body.header.stamp = self.frame, stamp
            body.pose.position.x, body.pose.position.y = track.position
            body.pose.position.z = 0.9
            body.pose.orientation.w = 1.0
            body.scale.x = body.scale.y = 0.72
            body.scale.z = 1.8
            body.color.r, body.color.g, body.color.a = 1.0, 0.5, 0.8
            path = Marker(type=Marker.LINE_STRIP, ns='prediction', id=track.id)
            path.header = body.header
            path.pose.orientation.w = 1.0
            path.scale.x = 0.06
            path.color.r, path.color.a = 1.0, 1.0
            path.points = [Point(x=track.position[0], y=track.position[1], z=0.1)] + [
                Point(x=w.x, y=w.y, z=0.1) for w in track.predict(self.horizon)]
            out.markers += [body, path]
        self.marker_pub.publish(out)


def main():
    rclpy.init()
    node = PeopleTrackerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
