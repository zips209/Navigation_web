"""Align with the table and approach it in odom after Nav2 arrives."""
import asyncio
from array import array
from collections import deque
from math import atan2, copysign, degrees, pi, radians
from pathlib import Path
import time

import numpy as np
import yaml
from scipy.spatial import ConvexHull, cKDTree

from demo_table import TABLE_EDGE_DISTANCE, imu_edge_distance
from ground import floor_plane
from .retreat import APPROACH_COMMAND, APPROACH_SCAN, APPROACH_STATUS, rotation, yaw
from .step_feedback import StepFeedback


# Navigation gateway divides positive x by 1.2. ELF3 at 0.225 continues
# about 9.6 cm after zero in the flat-floor simulation (head lidar origin).
FORWARD = .27
RUNOUT = .096
PERIOD = .05
MAX_AGE = .2
NEAR_LIMIT = TABLE_EDGE_DISTANCE - .10
FAR_LIMIT = TABLE_EDGE_DISTANCE + .05
STEP_DURATION = .85
OBSTACLE_TIMEOUT = 30
NEIGHBOR_RADIUS = .20
CONFIG = Path(__file__).with_suffix(".yaml")
STEP_CONFIG = Path("/opt/bxi/config/approach_step.yaml")


class Approach:
    def __init__(self, forward=FORWARD):
        self.forward = forward
        self.history = deque()
        self.stopped = None
        self.done = False

    def update(self, stamp, distance, age, grounded, step_end=None):
        self.history.append((stamp, distance))
        while len(self.history) > 1 and stamp - self.history[0][0] > .35:
            self.history.popleft()
        start, initial = self.history[0]
        speed = max(0., (initial-distance)/(stamp-start)) if stamp > start else 0.
        # No low-speed tail: it can drop below the gait's stepping threshold.
        if self.stopped is None:
            if step_end is not None:
                # Starting from rest has less runout than continuous walking.
                if grounded and stamp + age < step_end and distance > TABLE_EDGE_DISTANCE:
                    return self.forward
            elif distance > TABLE_EDGE_DISTANCE + RUNOUT + speed * (age + PERIOD/2):
                return self.forward
            self.stopped = stamp + age
        if (stamp - self.stopped >= .8 and grounded and stamp - start >= .25
                and np.ptp([d for _, d in self.history]) < .015):
            self.done = True
        return 0.


class TableApproach:
    """Turn, settle, walk straight and recheck against the same table center."""

    def __init__(self):
        config = yaml.safe_load(CONFIG.read_text())
        self.step_end = None
        self.tolerance = radians(config["alignment_tolerance_deg"])
        # Once turning, aim near the center so rebound won't immediately retrigger a turn.
        self.turn_target = min(self.tolerance, radians(3))
        self.realign = radians(config["heading_tolerance_deg"])
        self.reset()

    def reset(self):
        self.drive = None
        self.turn = 0.
        self.rebound = 0.
        self.stopped = None
        self.history = deque()
        self.done = False
        self.phase = "正在对准桌心"

    def update(self, stamp, distance, error, age, grounded):
        if self.drive is not None:
            if self.drive.stopped is None and abs(error) > self.realign:
                self.drive = None
                self.stopped = stamp + age
                self.phase = "正在停稳准备重新对准"
            else:
                speed = self.drive.update(stamp, distance, age, grounded, self.step_end)
                if (self.drive.done and abs(error) <= self.tolerance
                        and distance > FAR_LIMIT and self.step_end is None):
                    # Read once per correction, keeping the command constant mid-step.
                    path = STEP_CONFIG if STEP_CONFIG.exists() else CONFIG
                    speed = float(yaml.safe_load(path.read_text())["step_speed_mps"])
                    self.step_end = stamp + age + STEP_DURATION
                    self.drive = Approach(speed)
                self.phase = "正在确认停稳"
                if speed:
                    self.phase = "向前补走一步" if self.step_end is not None else "直线接近"
                if self.drive.done:
                    self.drive = None
                    self.done = abs(error) <= self.tolerance
                return speed, 0.

        target = self.tolerance
        if self.stopped is not None:
            target = self.turn_target
            self.history.append((stamp, error))
            while stamp - self.history[0][0] > .35:
                self.history.popleft()
            if (stamp - self.stopped < .8 or not grounded or stamp - self.history[0][0] < .25
                    or np.ptp([e for _, e in self.history]) > radians(1)):
                return 0., 0.
            # A short turn can twist the torso without fully turning the feet.
            # Compensate only for measured spring-back on a same-direction retry.
            if self.turn * error > 0:
                self.rebound = copysign(min(self.realign, max(0., abs(error) - self.stop_error)), error)
            self.turn = 0.
            self.stopped = None
            self.history.clear()

        if not self.turn:
            if not grounded:
                return 0., 0.
            if abs(error) <= target:
                self.rebound = 0.
                self.drive = Approach()
                self.phase = "已对准桌心"
                return 0., 0.
            self.phase = "正在对准桌心"
            # Gateway yaw is 1:1. Bound each pulse even when the feet don't turn.
            angle = abs(error + self.rebound)
            self.turn = copysign(min(.8, max(.4, 4 * angle)), error)
            self.turn_end = stamp + age + min(1., 2 * angle / abs(self.turn))
        elif (stamp + age >= self.turn_end
              or (error + self.rebound) * copysign(1., self.turn) <= self.turn_target / 2):
            self.stopped = stamp + age
            self.stop_error = error * copysign(1., self.turn)
            self.rebound = 0.
            self.phase = "正在复核转向落脚"
            return 0., 0.
        return 0., self.turn


class TableScene:
    def __init__(self, plan, geometry, points, position):
        self.outline = geometry[:-1, :2]
        self.center = geometry[-1, :2]
        self.height = plan["table"]["height"]
        self.hull = ConvexHull(self.outline).equations
        # Four actual hull planes reject distant returns before the full polygon test.
        normals = self.hull[:, :2]
        self.bounds = self.hull[np.r_[normals.argmin(axis=0), normals.argmax(axis=0)]]
        footprint = np.asarray(plan["footprint"])
        self.front = footprint[:, 0].max() + .03
        self.side = abs(footprint[:, 1]).max() + .03
        self.floor = floor_plane(points)
        if self.floor is None:
            raise RuntimeError("靠桌前未识别到地面")
        self.reference = None
        self.previous_corridor = np.empty((0, 3))
        self.prepare(points, position)

    def prepare(self, points, position):
        xyz = self.above_ground(points)
        distance = imu_edge_distance(self.outline, position)
        # Check the planned corridor before excluding any table returns.
        self.check_corridor(xyz, position, self.heading_error(position, 0.), distance)
        if self.obstacle:
            return
        # Only objects already on this tabletop and its central support can
        # accompany the surface through the 2D monitor. Never exempt the volume.
        z = xyz[:, 2]
        on_top = (z > self.height + .04) & (z <= self.height + .25)
        post = (np.linalg.norm(xyz[:, :2] - self.center, axis=1) < .08) & (z < self.height)
        self.reference = cKDTree(xyz[self.inside(xyz) & (on_top | post)])

    def above_ground(self, points):
        xyz = points.copy()
        xyz[:, 2] -= xyz[:, :2] @ self.floor[:2] + self.floor[2]
        return xyz[(xyz[:, 2] > .05) & (xyz[:, 2] < 1.8)]

    def inside(self, xyz):
        candidates = np.all(xyz[:, :2] @ self.bounds[:, :2].T + self.bounds[:, 2] <= .03, axis=1)
        candidates[candidates] = np.all(
            xyz[candidates, :2] @ self.hull[:, :2].T + self.hull[:, 2] <= .03, axis=1)
        return candidates

    def heading_error(self, position, heading):
        forward, lateral = (self.center - position) @ rotation(heading)
        return atan2(lateral, forward)

    def check_corridor(self, xyz, position, heading, distance):
        xy = (xyz[:, :2] - position) @ rotation(heading)
        x, y = xy.T
        z = xyz[:, 2]
        # Check the corridor before removing known surfaces. At table height
        # the ELF3 wrist reaches 21.5 cm from the lidar, plus 3 cm clearance.
        low = z < self.height - .05
        front = np.where(low, self.front, .245)
        side = np.where(low, self.side, .33)
        path = (x >= 0) & (x <= max(0., distance - TABLE_EDGE_DISTANCE) + front) & (abs(y) <= side)
        # Match in odom so a sparse return can be confirmed even as the robot moves.
        current = xyz[path]
        self.obstacle = None
        if len(current):
            tree = cKDTree(np.vstack((current, self.previous_corridor)))
            # The nearest point is the query itself. Require one more nearby return.
            supported = tree.query(current, k=2)[0][:, 1] <= NEIGHBOR_RADIUS
            if supported.any():
                i = np.flatnonzero(path)[supported.argmax()]
                self.obstacle = f"靠桌通道有障碍，前方 {x[i]:.2f} 米、高 {z[i]:.2f} 米"
        self.previous_corridor = current
        return xy

    def scan(self, points, position, heading, distance):
        xyz = self.above_ground(points)
        xy = self.check_corridor(xyz, position, heading, distance)
        z = xyz[:, 2]
        inside = self.inside(xyz)
        # Different viewpoints sample different parts of the planned tabletop.
        # Off-plane returns still need a match in the stationary 3D reference.
        known = inside & (abs(z - self.height) <= .04)
        other = inside & ~known
        known[other] = self.reference.query(xyz[other])[0] <= .06
        xy = xy[~known]
        r = np.linalg.norm(xy, axis=1)
        bins = np.rint((np.arctan2(xy[:, 1], xy[:, 0]) + pi) * 360 / pi).astype(int)
        ranges = np.full(721, np.inf, dtype=np.float32)
        np.minimum.at(ranges, bins[r >= .2], r[r >= .2])
        return ranges


async def approach_table(node, plan, check_control, result, timeout):
    from geometry_msgs.msg import Twist
    from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import LaserScan, PointCloud2
    from sensor_msgs_py.point_cloud2 import read_points_numpy
    from std_msgs.msg import UInt8
    from tf2_ros import Buffer, TransformException, TransformListener

    # Keep only the live window. A newer cloud may arrive before its matching TF.
    clouds = deque(maxlen=round(MAX_AGE / PERIOD))
    blocked = False
    monitor_ready = False
    waiting_for_data = False

    def receive(message):
        stamp = Time.from_msg(message.header.stamp)
        clouds.append((stamp.nanoseconds / 1e9, stamp, message))

    def status(message):
        nonlocal blocked, monitor_ready
        blocked = message.data == 1
        monitor_ready = True

    table = plan["table"]
    target = np.asarray([*table["outline"], [table["x"], table["y"]]])
    controller = TableApproach()
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    feedback = StepFeedback(node)
    cloud = node.create_subscription(PointCloud2, "/cloud_registered", receive,
                                     QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
    obstacle = node.create_subscription(UInt8, APPROACH_STATUS, status, qos_profile_sensor_data)
    scan = node.create_publisher(LaserScan, APPROACH_SCAN, 1)
    velocity = node.create_publisher(Twist, APPROACH_COMMAND, 1)
    scene = None
    blocked_since = None
    last = None

    def wait_for_data():
        nonlocal waiting_for_data, monitor_ready
        if not waiting_for_data:
            velocity.publish(Twist())
            controller.reset()
            waiting_for_data = True
            monitor_ready = False
            result["approach_phase"] = "已停车，等待实时点云和里程计恢复"

    def latest_frame():
        for seconds, stamp, message in reversed(tuple(clouds)):
            if last is not None and seconds <= last:
                continue
            if not 0 <= node.get_clock().now().nanoseconds / 1e9 - seconds <= MAX_AGE:
                continue
            if message.header.frame_id != "odom":
                raise RuntimeError("靠桌需要 odom 坐标系的配准点云")
            try:
                pose = buffer.lookup_transform("odom", "base_link", stamp).transform
                offset = buffer.lookup_transform("odom", "map", stamp).transform if scene is None else None
            except TransformException:
                continue
            xyz = read_points_numpy(message, field_names=["x", "y", "z"])
            xyz = xyz[np.isfinite(xyz).all(axis=1)]
            if len(xyz):
                return message, seconds, pose, offset, xyz

    def wait_for_clearance(reason):
        nonlocal blocked_since
        velocity.publish(Twist())
        if blocked_since is None:
            blocked_since = time.monotonic()
        result["approach_phase"] = f"{reason}，已停车等待障碍消失"

    result["approach_phase"] = "正在检查靠桌通道"
    deadline = time.monotonic() + timeout
    try:
        while time.monotonic() < deadline:
            await asyncio.sleep(.005)
            check_control()
            if blocked_since is not None and time.monotonic() - blocked_since >= OBSTACLE_TIMEOUT:
                raise TimeoutError(f"靠桌通道连续受阻 {OBSTACLE_TIMEOUT} 秒，已结束靠桌")
            if scene is None and not feedback.ready():
                continue
            frame = latest_frame()
            if frame is None:
                if scene is not None and node.get_clock().now().nanoseconds / 1e9 - last > MAX_AGE:
                    wait_for_data()
                continue
            message, seconds, pose, offset, xyz = frame
            position = np.array([pose.translation.x, pose.translation.y])
            heading = yaw(pose.rotation)
            last = seconds
            grounded = feedback.grounded()
            if scene is None or scene.reference is None:
                if not grounded:
                    continue
                if scene is None:
                    # Freeze map -> odom at alignment, before the rim leaves the lidar view.
                    geometry = target @ rotation(yaw(offset.rotation)).T + [offset.translation.x, offset.translation.y]
                    scene = TableScene(plan, geometry, xyz, position)
                    # Discard frames captured during floor fitting, even if the path is blocked.
                    last = node.get_clock().now().nanoseconds / 1e9
                else:
                    scene.prepare(xyz, position)
                    if not scene.obstacle:
                        last = node.get_clock().now().nanoseconds / 1e9
                if scene.obstacle:
                    wait_for_clearance(scene.obstacle)
                    continue
                if not blocked:
                    blocked_since = None
                monitor_ready = False
                result["approach_phase"] = "等待初始化后的实时点云"
                continue

            distance = imu_edge_distance(scene.outline, position)
            result["edge_distance"] = distance
            error = scene.heading_error(position, heading)
            result["heading_error_deg"] = degrees(error)
            ranges = scene.scan(xyz, position, heading, distance)
            laser = LaserScan(angle_min=-pi, angle_max=pi, angle_increment=pi/360,
                              scan_time=PERIOD, range_min=.2, range_max=12., ranges=array('f', ranges.tobytes()))
            laser.header.stamp = message.header.stamp
            laser.header.frame_id = "base_link"
            age = node.get_clock().now().nanoseconds / 1e9 - seconds
            if not 0 <= age <= MAX_AGE:
                wait_for_data()
                continue
            if waiting_for_data:
                waiting_for_data = False
                monitor_ready = False
                result["approach_phase"] = "实时点云已恢复，等待避障反馈"
            scan.publish(laser)
            if scene.obstacle or blocked:
                wait_for_clearance(scene.obstacle or "靠桌避障要求停车")
                continue
            blocked_since = None
            command = Twist()
            if monitor_ready:
                command.linear.x, command.angular.z = controller.update(
                    seconds, distance, error, age, grounded)
                result["approach_phase"] = controller.phase
            check_control()
            if not 0 <= node.get_clock().now().nanoseconds / 1e9 - seconds <= MAX_AGE:
                wait_for_data()
                continue
            velocity.publish(command)
            if controller.done:
                if not NEAR_LIMIT <= distance <= FAR_LIMIT:
                    result["approach_warning"] = (
                        f"停稳后距桌沿 {distance * 100:.1f} 厘米，超出 {NEAR_LIMIT * 100:.0f}～{FAR_LIMIT * 100:.0f} 厘米范围，继续抓取")
                return
        raise TimeoutError("等待靠桌点云、落脚反馈或到达超时")
    finally:
        try:
            if scene is not None:
                velocity.publish(Twist())
                await asyncio.sleep(.1)
        finally:
            node.destroy_publisher(velocity)
            node.destroy_publisher(scan)
            node.destroy_subscription(obstacle)
            node.destroy_subscription(cloud)
            feedback.close()
            listener.unregister()
