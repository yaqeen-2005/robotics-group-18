"""Footprint-aware escape: the recovery for a robot (or a long pallet) wedged against something.

Nav2's Spin and BackUp both refuse to move once the footprint already touches an
obstacle, and with a 1.8 m pallet they rarely help anyway: a spin sweeps a 1.1 m
radius, and BackUp never moved at all here (the velocity smoother clamped reverse
to 0). This server tries a small set of short motions -- forward / reverse
straights, gentle arcs and small turns -- on the local and global costmaps with
the current footprint, and drives the one that frees the footprint (or, if it is
already free, gets furthest from obstacles) without touching anything new on
the way. Reverse is limited to max_reverse (0.3 m): the LiDAR only looks forward,
so behind the robot we trust the SLAM map in the global costmap.

It serves nav2_msgs/action/BackUp under the name "escape", so the behaviour tree
can call it with the stock BackUp node:  <BackUp server_name="escape" .../>

    ros2 run g18_nav2 escape --ros-args -p use_sim_time:=true
"""
import math
import time

import numpy as np
import rclpy
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import PolygonStamped, TwistStamped
from nav2_msgs.action import BackUp
from nav2_msgs.msg import Costmap
from rclpy.action import ActionServer
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

LETHAL = 254          # nav2 cost of a cell occupied by an obstacle
INSCRIBED = 253
UNKNOWN = 255


# ------------------------------------------------------------------ pure geometry (unit tested)

class Grid:
    """A nav2 costmap: data[row=y, col=x], origin = world position of cell (0, 0)'s corner."""

    def __init__(self, data, resolution, origin_x, origin_y):
        self.data, self.res, self.ox, self.oy = data, resolution, origin_x, origin_y

    def costs(self, pts):
        """Cost under each world point; off-map points count as unknown."""
        i = np.floor((pts[:, 0] - self.ox) / self.res).astype(int)
        j = np.floor((pts[:, 1] - self.oy) / self.res).astype(int)
        inside = (i >= 0) & (j >= 0) & (i < self.data.shape[1]) & (j < self.data.shape[0])
        out = np.full(len(pts), UNKNOWN, dtype=int)
        out[inside] = self.data[j[inside], i[inside]]
        return out


def outline_points(footprint, step):
    """Points every `step` m along the polygon's edges (nav2 checks the outline, not the inside)."""
    pts = []
    for (x0, y0), (x1, y1) in zip(footprint, footprint[1:] + footprint[:1]):
        n = max(1, int(math.ceil(math.hypot(x1 - x0, y1 - y0) / step)))
        for k in range(n):
            pts.append((x0 + (x1 - x0) * k / n, y0 + (y1 - y0) * k / n))
    return np.array(pts)


def compose(a, b):
    """Pose b (in a's frame) expressed in the frame a lives in."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2])


def motion_pose(length, turn, s):
    """Pose after fraction s of a motion: drive `length` m (negative = reverse) while
    turning `turn` rad. length 0 = turn on the spot."""
    th = turn * s
    if abs(turn) < 1e-9:
        return (length * s, 0.0, 0.0)
    if abs(length) < 1e-9:
        return (0.0, 0.0, th)
    r = length / turn
    return (r * math.sin(th), r * (1 - math.cos(th)), th)


def candidates(max_forward, max_reverse):
    """(length, turn) motions to try, all short."""
    out = []
    for d in (0.1, 0.2, 0.3, 0.45):
        if d <= max_forward + 1e-9:
            out.append((d, 0.0))
    for d in (0.1, 0.2, 0.3):
        if d <= max_reverse + 1e-9:
            out.append((-d, 0.0))
    for d in (0.3, 0.45):
        if d <= max_forward + 1e-9:
            for deg in (15, 30, -15, -30):
                out.append((d, math.radians(deg)))
    if max_reverse >= 0.3 - 1e-9:
        for deg in (15, -15):
            out.append((-0.3, math.radians(deg)))
    for deg in (8, 15, 25, -8, -15, -25):
        out.append((0.0, math.radians(deg)))
    return out


def effort(length, turn):
    """Prefer small motions, forward over reverse (blind), driving over turning on the spot
    (the collision monitor stops on-the-spot turns near anything)."""
    e = abs(length) + 0.5 * abs(turn)
    if length < 0:
        e += 0.15
    if length == 0:
        e += 0.25
    return e


class Scorer:
    """Footprint collision on several costmaps; each grid comes with the robot's pose in its frame."""

    def __init__(self, footprint, grids_with_pose, step):
        self.outline = outline_points(footprint, step)
        self.grids = grids_with_pose

    def __call__(self, rel, unknown_is_lethal=False):
        """(lethal outline samples, sum of costs) with the robot moved by `rel` (robot frame)."""
        hits, total = 0, 0
        for grid, pose in self.grids:
            x, y, th = compose(pose, rel)
            c, s = math.cos(th), math.sin(th)
            pts = np.column_stack((x + c * self.outline[:, 0] - s * self.outline[:, 1],
                                   y + s * self.outline[:, 0] + c * self.outline[:, 1]))
            cost = grid.costs(pts)
            unknown = cost == UNKNOWN
            hits += int(np.count_nonzero((cost >= LETHAL) & ~unknown))
            if unknown_is_lethal:
                hits += int(np.count_nonzero(unknown))
            total += int(np.minimum(np.where(unknown, INSCRIBED, cost), INSCRIBED).sum())
        return hits, total


def plan_escape(scorer, max_forward=0.45, max_reverse=0.3, sample=0.03):
    """Best (length, turn, end_hits, end_cost), or None if no motion helps.

    In collision: the motion must never touch more than it starts with and must end
    free (or touching at most half as much). Free: it must stay free and end clearly further from obstacles."""
    hits0, cost0 = scorer((0.0, 0.0, 0.0))
    best = None
    for length, turn in candidates(max_forward, max_reverse):
        n = max(2, int(math.ceil(max(abs(length), abs(turn) * 0.9) / sample)))
        worst, end = 0, None
        for k in range(1, n + 1):
            # behind the robot only the global (SLAM) map has seen anything: unknown = blocked
            h, c = scorer(motion_pose(length, turn, k / n), unknown_is_lethal=length < 0)
            worst = max(worst, h)
            end = (h, c)
            if worst > hits0:
                break
        if worst > hits0:
            continue
        if hits0 > 0 and end[0] > 0 and end[0] > hits0 // 2:
            continue                       # must end free, or at least halve the overlap
        if hits0 == 0 and not end[1] < 0.9 * cost0:
            continue
        key = (end[0], end[1] * (1 + effort(length, turn)))
        if best is None or key < best[0]:
            best = (key, (length, turn, end[0], end[1]))
    return None if best is None else best[1]


# ------------------------------------------------------------------ ROS node

def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Escape(Node):
    def __init__(self):
        super().__init__('escape')
        self.max_reverse = self.declare_parameter('max_reverse', 0.3).value
        self.speed = self.declare_parameter('speed', 0.1).value
        self.turn_speed = self.declare_parameter('turn_speed', 0.3).value
        self.cb = ReentrantCallbackGroup()
        self.tf = Buffer()
        TransformListener(self.tf, self)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.maps = {}
        for name in ('local_costmap', 'global_costmap'):
            self.create_subscription(Costmap, f'/{name}/costmap_raw',
                                     lambda m, n=name: self.maps.__setitem__(n, m), latched,
                                     callback_group=self.cb)
        self.footprint_msg = None
        self.create_subscription(PolygonStamped, '/local_costmap/published_footprint',
                                 lambda m: setattr(self, 'footprint_msg', m), 10, callback_group=self.cb)
        self.cmd = self.create_publisher(TwistStamped, 'cmd_vel_nav', 10)
        ActionServer(self, BackUp, 'escape', self.execute, callback_group=self.cb)
        self.get_logger().info('escape recovery ready')

    def pose(self, frame):
        t = self.tf.lookup_transform(frame, 'base_link', Time()).transform
        return (t.translation.x, t.translation.y, yaw_of(t.rotation))

    def scorer(self):
        """Scorer for the robot where it is now, or None if something is missing."""
        if self.footprint_msg is None or 'local_costmap' not in self.maps:
            return None
        try:
            fp_frame = self.footprint_msg.header.frame_id
            px, py, pth = self.pose(fp_frame)
            c, s = math.cos(-pth), math.sin(-pth)
            footprint = [(c * (p.x - px) - s * (p.y - py), s * (p.x - px) + c * (p.y - py))
                         for p in self.footprint_msg.polygon.points]
            grids = []
            for msg in self.maps.values():
                md = msg.metadata
                data = np.frombuffer(bytes(msg.data), dtype=np.uint8).reshape(md.size_y, md.size_x)
                grids.append((Grid(data, md.resolution, md.origin.position.x, md.origin.position.y),
                              self.pose(msg.header.frame_id)))
        except Exception as e:      # TF not ready
            self.get_logger().warn(f'escape: {e}')
            return None
        res = min(m.metadata.resolution for m in self.maps.values())
        return Scorer(footprint, grids, res / 2)

    def stop(self):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        self.cmd.publish(msg)

    def execute(self, goal_handle):
        t0 = self.get_clock().now()
        result = BackUp.Result()

        def finish(code, text, ok=False):
            result.error_code, result.error_msg = code, text
            el = (self.get_clock().now() - t0).nanoseconds
            result.total_elapsed_time = Duration(sec=el // 10**9, nanosec=el % 10**9)
            self.get_logger().info(f'escape: {text}')
            (goal_handle.succeed if ok else goal_handle.abort)()
            return result

        scorer = self.scorer()
        if scorer is None:
            return finish(BackUp.Result.TF_ERROR, 'no costmap, footprint or TF yet')
        hits0, cost0 = scorer((0.0, 0.0, 0.0))
        plan = plan_escape(scorer, max_reverse=self.max_reverse)
        if plan is None:
            return finish(BackUp.Result.COLLISION_AHEAD,
                          f'no short motion helps (footprint touches {hits0} lethal cells)')
        length, turn, hits1, cost1 = plan
        self.get_logger().info(f'escape: {hits0} lethal cells, cost {cost0} -> drive {length:+.2f} m '
                               f'turning {math.degrees(turn):+.0f} deg -> {hits1} lethal, cost {cost1}')

        if abs(length) > 1e-9:
            v = math.copysign(self.speed, length)
            w = v * turn / length
            duration = abs(length) / self.speed
        else:
            v, w = 0.0, math.copysign(self.turn_speed, turn)
            duration = abs(turn) / self.turn_speed
        allowance = goal_handle.request.time_allowance.sec + goal_handle.request.time_allowance.nanosec * 1e-9
        deadline = time.monotonic() + max(3 * duration + 3.0, allowance or 0.0)
        start = self.pose('odom')
        last_progress, last_amount = time.monotonic(), 0.0
        fb = BackUp.Feedback()
        while rclpy.ok():
            if goal_handle.is_cancel_requested:
                self.stop()
                goal_handle.canceled()
                return result
            try:
                now = self.pose('odom')
            except Exception:
                self.stop()
                return finish(BackUp.Result.TF_ERROR, 'lost odom->base_link')
            travelled = math.hypot(now[0] - start[0], now[1] - start[1])
            turned = abs(math.remainder(now[2] - start[2], math.tau))
            amount = travelled if abs(length) > 1e-9 else turned
            target = abs(length) if abs(length) > 1e-9 else abs(turn)
            if amount >= target - 0.01:
                break
            if amount > last_amount + 0.01:
                last_progress, last_amount = time.monotonic(), amount
            if time.monotonic() > deadline or time.monotonic() - last_progress > 3.0:
                self.stop()   # e.g. the collision monitor stopped a turn on the spot
                return finish(BackUp.Result.TIMEOUT, f'no progress ({amount:.2f} of {target:.2f})')
            msg = TwistStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = 'base_link'
            msg.twist.linear.x, msg.twist.angular.z = v, w
            self.cmd.publish(msg)
            fb.distance_traveled = float(travelled)
            goal_handle.publish_feedback(fb)
            time.sleep(0.05)
        self.stop()
        after = self.scorer()
        hits2 = after((0.0, 0.0, 0.0))[0] if after else hits1
        return finish(BackUp.Result.NONE, f'done: footprint touches {hits2} lethal cells (was {hits0})', ok=True)


def main():
    rclpy.init()
    node = Escape()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.stop()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
