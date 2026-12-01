#!/usr/bin/env python3
"""Integration-test probe: talks to the running nodes and prints one JSON line.

  check.py detect [--max N]          call /grasp_detector/detect_grasps, also capture ~/grasps + markers
  check.py count --topic T --secs S  count messages on a PoseArray topic
  check.py tf --parent P --child C   look up a transform (4x4 matrix)
  check.py pick                      call /grasp_executor/pick
"""
import argparse
import json
import sys
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseArray
from rclpy.node import Node
from rclpy.time import Time
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import MarkerArray

from gsnet_grasp import geometry as g
from gsnet_grasp_interfaces.srv import DetectGrasps


def spin_until(node, fut, timeout):
    end = time.time() + timeout
    while rclpy.ok() and not fut.done() and time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    return fut.done()


def call(node, srv_type, name, req, timeout):
    cli = node.create_client(srv_type, name)
    if not cli.wait_for_service(timeout_sec=10.0):
        return None, f"service {name} not available"
    fut = cli.call_async(req)
    if not spin_until(node, fut, timeout):
        return None, f"service {name} timed out after {timeout}s"
    return fut.result(), None


def detect(node, a):
    got = {"poses": None, "markers": None}
    node.create_subscription(PoseArray, "/grasp_detector/grasps", lambda m: got.__setitem__("poses", m), 10)
    node.create_subscription(MarkerArray, "/grasp_detector/grasp_markers",
                             lambda m: got.__setitem__("markers", m), 10)
    for _ in range(10):   # let the subscriptions match before triggering
        rclpy.spin_once(node, timeout_sec=0.1)
    t0 = time.time()
    res, err = call(node, DetectGrasps, "/grasp_detector/detect_grasps",
                    DetectGrasps.Request(max_grasps=a.max), a.timeout)
    out = {"latency_s": round(time.time() - t0, 3)}
    if err:
        return {**out, "error": err}
    end = time.time() + 2.0
    while res.success and time.time() < end and (got["poses"] is None or got["markers"] is None):
        rclpy.spin_once(node, timeout_sec=0.1)
    grasps = []
    for gr in res.grasps:
        p, q = gr.pose.pose.position, gr.pose.pose.orientation
        R = g.quat_to_matrix(q.x, q.y, q.z, q.w)
        grasps.append({"frame": gr.pose.header.frame_id, "p": [p.x, p.y, p.z],
                       "q": [q.x, q.y, q.z, q.w], "z_axis": R[:, 2].tolist(),
                       "width": gr.width, "depth": gr.depth, "score": gr.score})
    pa, ma = got["poses"], got["markers"]
    return {**out, "success": res.success, "message": res.message, "grasps": grasps,
            "posearray_len": None if pa is None else len(pa.poses),
            "posearray_frame": None if pa is None else pa.header.frame_id,
            "markers_added": None if ma is None else sum(1 for m in ma.markers if m.action == 0)}


def count(node, a):
    n = {"k": 0}
    node.create_subscription(PoseArray, a.topic, lambda m: n.__setitem__("k", n["k"] + 1), 10)
    end = time.time() + a.secs
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    return {"count": n["k"]}


def tf(node, a):
    buf = Buffer()
    TransformListener(buf, node)
    end = time.time() + 5.0
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
        if buf.can_transform(a.parent, a.child, Time()):
            t = buf.lookup_transform(a.parent, a.child, Time())
            tr, q = t.transform.translation, t.transform.rotation
            return {"T": g.transform_to_matrix(tr.x, tr.y, tr.z, q.x, q.y, q.z, q.w).tolist()}
    return {"error": f"no TF {a.parent} -> {a.child}"}


def pick(node, a):
    t0 = time.time()
    res, err = call(node, Trigger, "/grasp_executor/pick", Trigger.Request(), a.timeout)
    out = {"latency_s": round(time.time() - t0, 3)}
    if err:
        return {**out, "error": err}
    return {**out, "success": res.success, "message": res.message}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=["detect", "count", "tf", "pick"])
    ap.add_argument("--max", type=int, default=0)
    ap.add_argument("--timeout", type=float, default=60.0)
    ap.add_argument("--topic", default="/grasp_detector/grasps")
    ap.add_argument("--secs", type=float, default=3.0)
    ap.add_argument("--parent", default="world")
    ap.add_argument("--child", default="camera_color_optical_frame")
    a = ap.parse_args()
    rclpy.init()
    node = Node("itest_probe")
    try:
        out = {"detect": detect, "count": count, "tf": tf, "pick": pick}[a.cmd](node, a)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    json.dump(out, sys.stdout, default=lambda o: float(o) if isinstance(o, np.floating) else str(o))
    print()


if __name__ == "__main__":
    main()
