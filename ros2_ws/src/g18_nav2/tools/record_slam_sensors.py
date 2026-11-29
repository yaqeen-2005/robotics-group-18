#!/usr/bin/env python3
"""Record wheel encoder angles and /scan_raw from the ROS simulation in Peifeng's
g18-slam-sensors-v1 format (header line, then one row per scan), so a drive made
with Nav2 can be replayed by webots/localization tools and compare_perception.py.

    python3 src/g18_nav2/tools/record_slam_sensors.py drive.jsonl     # Ctrl+C to stop
"""
import json, math, sys, rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState, LaserScan
rclpy.init()
n = rclpy.create_node('sensor_recorder', parameter_overrides=[Parameter('use_sim_time', value=True)])
out = open(sys.argv[1], 'w', buffering=1)
wheels = {}
header = [False]
def on_js(m):
    for name, pos in zip(m.name, m.position):
        if 'wheel' in name:
            wheels[name] = pos
def on_scan(m):
    if 'left_wheel_motor' not in wheels or 'right_wheel_motor' not in wheels:
        return
    if not header[0]:
        out.write(json.dumps({"schema": "g18-slam-sensors-v1", "sampling_period_ms": 32,
            "wheel_radius_m": 0.15, "wheel_track_m": 0.82,
            "lidar": {"name": "front_lidar", "horizontal_resolution": len(m.ranges),
                      "horizontal_fov_rad": abs(m.angle_max - m.angle_min) + abs(m.angle_increment),
                      "min_range_m": m.range_min, "max_range_m": m.range_max,
                      "translation_m": [0.52, 0.0, 0.13], "yaw_rad": 0.0}}) + "\n")
        header[0] = True
    t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
    out.write(json.dumps({"time_s": t,
        "wheel_angles_rad": [wheels['left_wheel_motor'], wheels['right_wheel_motor']],
        "ranges_m": [r if math.isfinite(r) else None for r in m.ranges]}) + "\n")
n.create_subscription(JointState, '/joint_states', on_js, 50)
n.create_subscription(LaserScan, '/scan_raw', on_scan, qos_profile_sensor_data)
try:
    rclpy.spin(n)
except (KeyboardInterrupt, ExternalShutdownException):
    pass
finally:
    out.close()
