#!/usr/bin/env python3
"""Record every /scan with the scanner's pose in the map frame, for offline replay.

    python3 tools/record_people_scans.py scans.jsonl      # Ctrl+C to stop

Writes one JSON line per scan ({t, pose: [x, y, yaw], amin, amax, inc, rmin,
rmax, r: [...]}) and, on exit, the last /map as scans.jsonl.map.json.
The pose is found exactly as people_tracker does it (odom -> scanner at the
scan stamp, latest map -> odom), so a replay sees what the node saw.
Replay and score the recording with tools/people_replay.py.
"""
import collections
import json
import math
import os
import sys

import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.executors import ExternalShutdownException
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def main():
    path = sys.argv[1] if len(sys.argv) > 1 else 'scans.jsonl'
    rclpy.init()
    node = rclpy.create_node('people_scan_recorder',
                             parameter_overrides=[Parameter('use_sim_time', value=True)])
    tf = Buffer()
    TransformListener(tf, node, spin_thread=True)
    out = open(path, 'w', buffering=1)
    queue, last_map, stats = collections.deque(), {}, [0, 0]

    def stamp(scan):
        return scan.header.stamp.sec + scan.header.stamp.nanosec * 1e-9

    def pose_of(scan):
        try:
            o = tf.lookup_transform('odom', scan.header.frame_id,
                                    Time.from_msg(scan.header.stamp)).transform
            m = tf.lookup_transform('map', 'odom', Time()).transform
        except Exception:
            return None
        cy = yaw_of(m.rotation)
        c, s = math.cos(cy), math.sin(cy)
        ox, oy = o.translation.x, o.translation.y
        return [m.translation.x + c * ox - s * oy, m.translation.y + s * ox + c * oy,
                cy + yaw_of(o.rotation)]

    def drain():
        while queue:
            scan = queue[0]
            pose = pose_of(scan)
            if pose is None:
                if stamp(queue[-1]) - stamp(scan) < 1.0:
                    return
                queue.popleft()
                stats[1] += 1
                continue
            queue.popleft()
            stats[0] += 1
            out.write(json.dumps({
                't': stamp(scan), 'pose': pose, 'amin': scan.angle_min, 'amax': scan.angle_max,
                'inc': scan.angle_increment, 'rmin': scan.range_min, 'rmax': scan.range_max,
                'r': [round(x, 3) if math.isfinite(x) else None for x in scan.ranges]}) + '\n')

    node.create_subscription(LaserScan, '/scan', lambda m: queue.append(m),
                             qos_profile_sensor_data)
    node.create_subscription(OccupancyGrid, '/map', lambda m: last_map.__setitem__('m', m),
                             QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    node.create_timer(0.05, drain)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        print(f'recorded {stats[0]} scans, dropped {stats[1]}', flush=True)
        m = last_map.get('m')
        if m:
            json.dump({'res': m.info.resolution, 'ox': m.info.origin.position.x,
                       'oy': m.info.origin.position.y, 'w': m.info.width, 'h': m.info.height,
                       'data': list(m.data)}, open(path + '.map.json', 'w'))
        sys.stdout.flush()
        os._exit(0)   # the listener's spin thread would otherwise keep the process alive


if __name__ == '__main__':
    main()
