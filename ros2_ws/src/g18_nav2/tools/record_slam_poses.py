#!/usr/bin/env python3
"""Record the SLAM pose (map->base_link) and wheel odometry (odom->base_link) at
5 Hz sim time, one JSON line each, for slam_drift.py.

    python3 src/g18_nav2/tools/record_slam_poses.py poses.jsonl     # Ctrl+C to stop
"""
import json, math, sys, rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.parameter import Parameter
from tf2_ros import Buffer, TransformListener
rclpy.init()
n = rclpy.create_node('pose_recorder', parameter_overrides=[Parameter('use_sim_time', value=True)])
tf = Buffer(); TransformListener(tf, n)
out = open(sys.argv[1], 'w', buffering=1)
def pose(parent):
    t = tf.lookup_transform(parent, 'base_link', rclpy.time.Time())
    q = t.transform.rotation
    return [t.transform.translation.x, t.transform.translation.y, 2 * math.atan2(q.z, q.w)]
def tick():
    try:
        out.write(json.dumps({'t': n.get_clock().now().nanoseconds / 1e9,
                              'map': pose('map'), 'odom': pose('odom')}) + '\n')
    except Exception:
        pass
n.create_timer(0.2, tick)
try:
    rclpy.spin(n)
except (KeyboardInterrupt, ExternalShutdownException):
    pass
finally:
    out.close()
