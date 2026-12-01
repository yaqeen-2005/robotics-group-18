"""SLAM Toolbox localisation and Nav2 path execution for the shared delivery controller."""
from collections import deque
import math

from control_msgs.srv import SetOdometry
from geometry_msgs.msg import PolygonStamped, PoseStamped, TwistStamped
from nav2_msgs.action import FollowPath
from nav_msgs.msg import Odometry, Path
from rclpy.action import ActionClient
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

from common.clearance import FIXED_DECK, cargo_footprint
from delivery import Request


def stamp_s(stamp):
    return stamp.sec + stamp.nanosec*1e-9


def yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))


class MissionNavigation:
    def __init__(self,node):
        self.node = node
        self.tf = Buffer()
        self.listener = TransformListener(self.tf,node)
        self.client = ActionClient(node,FollowPath,'/follow_path')
        self.reset_odom = node.create_client(SetOdometry,'/diffdrive_controller/set_odometry')
        self.odom = deque(maxlen=2400)
        self.reset = None
        self.outline = {}
        self.route = self.handle = None
        self.generation = 0
        self.error = ''
        self.path_failure = ''
        self.cmd = None
        self.now = 0.
        node.create_subscription(Odometry,'/odom',self.on_odom,10)
        node.create_subscription(TwistStamped,'/cmd_vel',self.on_cmd,10)
        for who in ('local','global'):
            node.create_subscription(PolygonStamped,f'/{who}_costmap/published_footprint',
                lambda msg,k=who:self.on_footprint(msg,k),10)

    def on_cmd(self,msg):
        if self.handle and abs(stamp_s(msg.header.stamp)-self.now)<.5:
            self.cmd = stamp_s(msg.header.stamp),msg.twist.linear.x,msg.twist.angular.z

    def on_odom(self,msg):
        t = stamp_s(msg.header.stamp)
        if not self.odom or t-self.odom[-1][0]>=.1:
            self.odom.append((t,msg.pose.pose))

    def on_footprint(self,msg,who):
        points = [(p.x,p.y) for p in msg.polygon.points]
        if len(points)==4:
            self.outline[who] = (stamp_s(msg.header.stamp),math.dist(points[0],points[1]),
                                 math.dist(points[1],points[2]))

    def footprint_ready(self,cargo,mode,now):
        deck = FIXED_DECK if mode=='fixed' else cargo['deck_size_m'] if cargo else None
        points = cargo_footprint(deck)
        width = math.dist(points[0],points[1])+.10
        length = math.dist(points[1],points[2])+.10
        return len(self.outline)==2 and all(now-t<3. and abs(w-width)<.025 and abs(h-length)<.025
                                             for t,w,h in self.outline.values())

    def restore(self,checkpoint):
        self.cancel()
        self.error = ''
        if not self.odom or not self.reset_odom.service_is_ready():
            self.error = 'ROS odometry recovery unavailable'
            self.node.get_logger().warn(self.error)
            return
        t,p = min(self.odom,key=lambda pair:abs(pair[0]-checkpoint))
        if abs(t-checkpoint)>.25:
            self.error = 'ROS recovery checkpoint expired'
            self.node.get_logger().warn(self.error)
            return
        req = SetOdometry.Request()
        req.x,req.y,req.yaw = p.position.x,p.position.y,yaw(p.orientation)
        self.reset = self.reset_odom.call_async(req)

    def pose(self,now,parking):
        self.now = now
        if self.reset:
            if not self.reset.done():
                return None
            response = self.reset.result()
            self.reset = None
            if not response.success:
                self.error = 'Odometry reset declined: '+response.message
                self.node.get_logger().warn(self.error)
        if self.error:
            return None
        try:
            tf = self.tf.lookup_transform('map','base_link',Time())
        except TransformException:
            return None
        if abs(now-stamp_s(tf.header.stamp))>.65:
            return None
        p,q = tf.transform.translation,tf.transform.rotation
        c,s = math.cos(parking[2]),math.sin(parking[2])
        return parking[0]+c*p.x-s*p.y, parking[1]+s*p.x+c*p.y, math.remainder(parking[2]+yaw(q),math.tau)

    def cancel(self):
        if self.route is not None:
            self.generation += 1
            if self.handle:
                self.handle.cancel_goal_async()
            self.handle = self.route = self.cmd = None

    def follow(self,now,pose,route,parking):
        if self.route is not route:
            self.cancel()
            if not self.client.server_is_ready():
                return Request(stop=True)
            msg = FollowPath.Goal()
            path = Path()
            path.header.frame_id = 'map'
            path.header.stamp = self.node.get_clock().now().to_msg()
            c,s = math.cos(parking[2]), math.sin(parking[2])
            start = pose[:2]
            for end in route:
                n = max(1,math.ceil(math.dist(start,end)/.10))
                angle = math.atan2(end[1]-start[1],end[0]-start[0])-parking[2]
                for i in range(0 if not path.poses else 1,n+1):
                    x = start[0]+(end[0]-start[0])*i/n-parking[0]
                    y = start[1]+(end[1]-start[1])*i/n-parking[1]
                    pt = PoseStamped(header=path.header)
                    pt.pose.position.x,pt.pose.position.y = c*x+s*y,-s*x+c*y
                    pt.pose.orientation.z,pt.pose.orientation.w = math.sin(angle/2),math.cos(angle/2)
                    path.poses.append(pt)
                start = end
            msg.path,msg.controller_id,msg.goal_checker_id = path,'FollowPath','general_goal_checker'
            self.route = route
            gen = self.generation
            sent = self.client.send_goal_async(msg)
            def accepted(future):
                handle = future.result()
                if not handle.accepted:
                    if gen==self.generation:
                        self.path_failure = 'Nav2 rejected route'
                    return
                if gen!=self.generation:
                    handle.cancel_goal_async()
                    return
                self.handle = handle
                def finished(f):
                    if gen==self.generation:
                        self.handle = self.cmd = None
                        if f.result().status!=4:
                            self.path_failure = 'Nav2 failed to follow route'
                handle.get_result_async().add_done_callback(finished)
            sent.add_done_callback(accepted)
        if not self.cmd or now-self.cmd[0]>.35:
            return Request(stop=True)
        return Request(v=self.cmd[1],w=self.cmd[2])
