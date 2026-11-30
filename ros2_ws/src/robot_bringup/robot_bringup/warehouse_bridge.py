"""webots_ros2 plugin: warehouse radio and raw lift access for the pallet robot.

Runs inside the robot's ``<extern>`` controller (webots_ros2_driver), next to
ros2_control, which owns the wheels. This file only forwards data; task logic,
pickup decisions and cargo handling belong to the teammates' nodes.

Topics
  /warehouse/status          std_msgs/String  JSON ``warehouse_status`` packets (channel 18)
  /warehouse/command_result  std_msgs/String  JSON ``command_result`` replies (channel 18)
  /warehouse/command         std_msgs/String  JSON commands sent to the facility (channel 19)
  /lift/command              std_msgs/Float64 target platform height in metres (0.0 - 0.6)
  /lift/height               std_msgs/Float64 measured platform height
  /lift/moving               std_msgs/Bool    true while the lift is travelling; do not drive
"""
import json
import math
import os
from pathlib import Path
import sys

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float64, String
from geometry_msgs.msg import TwistStamped

LIFT_MAX = 0.60
WHEEL_RADIUS = 0.15
STOPPED_SPEED = 0.01      # m/s at the tyre, as in the manual controller
STOPPED_TIME = 0.4        # s the wheels must be still before the lift may move
LIFT_TOLERANCE = 0.003    # m
LIFT_PUBLISH_PERIOD = 0.1  # s


class WarehouseBridge:
    def init(self, webots_node, properties):
        self.robot = webots_node.robot
        self.step_ms = int(self.robot.getBasicTimeStep())
        self.dt = self.step_ms / 1000.0

        if not rclpy.ok():
            rclpy.init(args=None)
        self.node = rclpy.create_node('warehouse_bridge',parameter_overrides=[
            rclpy.parameter.Parameter('use_sim_time',value=True)])
        log = self.node.get_logger()

        # Warehouse radio. Devices exist only in worlds that add them to extensionSlot.
        self.rx = self.robot.getDevice('warehouse_events')
        self.tx = self.robot.getDevice('warehouse_commands')
        if self.rx is not None:
            self.rx.enable(self.step_ms)
        else:
            log.warn('No warehouse_events receiver in this world; /warehouse/* is inactive.')

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status_pub = self.node.create_publisher(String, '/warehouse/status', latched)
        self.result_pub = self.node.create_publisher(String, '/warehouse/command_result', 10)
        self.node.create_subscription(String, '/warehouse/command', self._on_command, 10)

        # Lift. The two telescope stages only follow the platform visually.
        self.lift = self.robot.getDevice('lift_motor')
        self.lift_sensor = self.robot.getDevice('lift_sensor')
        self.lift_stages = [self.robot.getDevice('lift_stage1_motor'),
                            self.robot.getDevice('lift_stage2_motor')]
        self.lift_sensor.enable(self.step_ms)
        self.lift.setVelocity(0.25)
        self.lift.setPosition(0.0)
        for stage in self.lift_stages:
            stage.setVelocity(0.5)
            stage.setPosition(0.0)
        self.lift_target = 0.0
        self.pending_lift = None

        # Wheel encoders, read only, for the stationary check before lifting.
        self.encoders = [self.robot.getDevice('left_wheel_sensor'),
                         self.robot.getDevice('right_wheel_sensor')]
        for sensor in self.encoders:
            if sensor.getSamplingPeriod() == 0:
                sensor.enable(self.step_ms)
        self.previous_angles = None
        self.stopped_for = 0.0

        self.height_pub = self.node.create_publisher(Float64, '/lift/height', 10)
        self.moving_pub = self.node.create_publisher(Bool, '/lift/moving', 10)
        # The drive controller only reports the wheel joints. Without these,
        # robot_state_publisher has no TF for the lift links (RViz: "No transform").
        self.joint_pub = self.node.create_publisher(JointState, '/joint_states', 10)
        self.node.create_subscription(Float64, '/lift/command', self._on_lift_command, 10)
        self.since_lift_publish = 0.0
        self.mission = None
        if os.getenv('G18_ROS_MISSION')=='1':
            self.start_mission()

        log.info('Warehouse bridge ready.')

    def start_mission(self):
        import site
        # The ROS driver embeds system Python. Load optional camera models
        # from a compatible Linux venv without replacing its ROS packages.
        env = Path(os.getenv('G18_VISION_ENV', Path.home()/'.venvs/g18-mission'))
        packages = env/'lib'/f'python{sys.version_info.major}.{sys.version_info.minor}'/'site-packages'
        if packages.is_dir():
            site.addsitedir(str(packages))
            sys.path.remove(str(packages))
            sys.path.insert(0,str(packages))
        repo = Path(os.environ['G18_REPO'])
        root = repo/'webots'
        sys.path[:0] = [str(p) for p in (root/'controllers/pallet_robot',root,
                        repo/'ros2_ws/src/navigation',repo/'ros2_ws/src/camera')]
        from lidar import LidarSensor
        from motion_controller import MotionController
        from odometry import WheelOdometry
        from sensor_interface import SensorInterface
        from mission_runtime import MissionRuntime
        from robot_bringup.mission_navigation import MissionNavigation
        self.lidar = LidarSensor(self.robot,self.step_ms)
        self.odom = WheelOdometry(WHEEL_RADIUS,.911)
        self.sensors = SensorInterface(self.lidar.resolution,self.lidar.fov,
                            self.lidar.lidar.getMinRange(),self.lidar.lidar.getMaxRange())
        self.drive_pub = self.node.create_publisher(TwistStamped,'/warehouse/drive',10)
        self.keyboard = self.robot.getKeyboard()
        self.keyboard.enable(self.step_ms)
        self.mission = MissionRuntime(self.robot,self.step_ms,self.lidar.lidar,
                              MotionController(),root,MissionNavigation(self.node))

    def run_mission(self):
        now = self.robot.getTime()
        keys = set()
        key = self.keyboard.getKey()
        while key!=-1:
            keys.add(key & 0xffff)
            key = self.keyboard.getKey()
        takeover = bool(keys.intersection(map(ord,' WASDUJ')))
        manual = (.60*((87 in keys)-(83 in keys)),.50*((65 in keys)-(68 in keys)))
        if 32 in keys:
            manual = (0.,0.)
            self.pending_lift = self.lift_sensor.getValue()
        jog = (ord('U') in keys)-(ord('J') in keys)
        if jog and self.stopped_for>=STOPPED_TIME and 32 not in keys:
            self.pending_lift = LIFT_MAX if jog>0 else 0.
        elif getattr(self,'jog',0):
            self.pending_lift = self.lift_sensor.getValue()
        self.jog = jog
        valid = self.odom.update(*(e.getValue() for e in self.encoders),now)
        frame = self.sensors.capture(now,self.lidar.get_scan(),self.odom,valid)
        h = self.lift_sensor.getValue()
        moving = self.pending_lift is not None or abs(h-self.lift_target)>LIFT_TOLERANCE
        v,w,lift = self.mission.step(now,frame,h,self.stopped_for>=STOPPED_TIME,moving,manual,takeover)
        if lift is not None:
            self.pending_lift = lift
        cmd = TwistStamped()
        cmd.header.stamp = self.node.get_clock().now().to_msg()
        cmd.twist.linear.x,cmd.twist.angular.z = float(v),float(w)
        self.drive_pub.publish(cmd)

    # ---- callbacks -------------------------------------------------------

    def _on_command(self, msg):
        if self.tx is None:
            self.node.get_logger().warn('No warehouse_commands emitter; command dropped.')
            return
        try:
            json.loads(msg.data)
        except json.JSONDecodeError as error:
            self.node.get_logger().error(f'/warehouse/command is not JSON: {error}')
            return
        self.tx.send(msg.data.encode('utf-8'))

    def _on_lift_command(self, msg):
        if not math.isfinite(msg.data):
            self.node.get_logger().error('Lift command must be a finite height.')
            return
        self.pending_lift = max(0.0, min(LIFT_MAX, msg.data))

    # ---- per simulation step ---------------------------------------------

    def step(self):
        for _ in range(8 if self.mission else 1):
            rclpy.spin_once(self.node, timeout_sec=0)
        self._forward_radio()
        self._update_lift()
        if self.mission:
            self.run_mission()

    def _forward_radio(self):
        if self.rx is None:
            return
        while self.rx.getQueueLength() > 0:
            text = self.rx.getString()
            self.rx.nextPacket()
            try:
                kind = json.loads(text).get('type')
            except (json.JSONDecodeError, AttributeError):
                self.node.get_logger().warn('Ignored a non-JSON warehouse packet.')
                continue
            msg = String(data=text)
            if kind == 'command_result':
                self.result_pub.publish(msg)
            else:
                self.status_pub.publish(msg)
                if self.mission and kind=='warehouse_status':
                    self.mission.packet = json.loads(text)

    def _update_lift(self):
        angles = [sensor.getValue() for sensor in self.encoders]
        speed = math.inf
        if all(math.isfinite(a) for a in angles) and self.previous_angles is not None:
            speed = max(abs(a - b) * WHEEL_RADIUS / self.dt
                        for a, b in zip(angles, self.previous_angles))
        self.previous_angles = angles
        self.stopped_for = self.stopped_for + self.dt if speed < STOPPED_SPEED else 0.0

        height = self.lift_sensor.getValue()
        if not math.isfinite(height):
            return

        if self.pending_lift is not None:
            if self.stopped_for >= STOPPED_TIME:
                self.lift_target = self.pending_lift
                self.lift.setPosition(self.lift_target)
                self.pending_lift = None
            # Otherwise keep the request until the wheels have been still long enough.

        extension = max(0.0, min(LIFT_MAX, height))
        for index, stage in enumerate(self.lift_stages, 1):
            stage.setPosition(extension * index / 3)

        self.since_lift_publish += self.dt
        if self.since_lift_publish >= LIFT_PUBLISH_PERIOD:
            self.since_lift_publish = 0.0
            moving = self.pending_lift is not None or abs(height - self.lift_target) > LIFT_TOLERANCE
            self.height_pub.publish(Float64(data=height))
            self.moving_pub.publish(Bool(data=moving))
            joints = JointState()
            t = self.robot.getTime()       # simulation time, the same clock as /clock
            joints.header.stamp.sec = int(t)
            joints.header.stamp.nanosec = int((t - int(t)) * 1e9)
            joints.name = ['lift_motor', 'lift_stage1_motor', 'lift_stage2_motor']
            joints.position = [height, extension / 3, extension * 2 / 3]
            self.joint_pub.publish(joints)
