"""Align with the table and approach it in odom after Nav2 arrives."""
import asyncio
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
TOLERANCE = .05
CONFIG = Path(__file__).with_suffix(".yaml")


class Approach:
    def __init__(self):
        self.history = deque()
        self.stopped = None
        self.done = False

    def update(self, stamp, distance, age, grounded):
        self.history.append((stamp, distance))
        while len(self.history) > 1 and stamp - self.history[0][0] > .35:
            self.history.popleft()
        start, initial = self.history[0]
        speed = max(0., (initial-distance)/(stamp-start)) if stamp > start else 0.
        # No low-speed tail: it can drop below the gait's stepping threshold.
        if self.stopped is None:
            if distance > TABLE_EDGE_DISTANCE + RUNOUT + speed * (age + PERIOD/2):
                return FORWARD
            self.stopped = stamp + age
        if (stamp - self.stopped >= .8 and grounded and stamp - start >= .25
                and np.ptp([d for _, d in self.history]) < .015):
            if abs(distance - TABLE_EDGE_DISTANCE) > TOLERANCE:
                raise RuntimeError(f"靠桌停稳后距桌沿 {distance:.2f} 米，超出抓取范围")
            self.done = True
        return 0.


class TableApproach:
    """Turn, settle, walk straight and recheck against the same table center."""

    def __init__(self):
        config = yaml.safe_load(CONFIG.read_text())
        self.tolerance = radians(config["alignment_tolerance_deg"])
        self.realign = radians(config["heading_tolerance_deg"])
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
                speed = self.drive.update(stamp, distance, age, grounded)
                self.phase = "直线接近" if speed else "正在确认停稳"
                if self.drive.done:
                    self.drive = None
                    self.done = abs(error) <= self.tolerance
                return speed, 0.

        if self.stopped is not None:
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
            if abs(error) <= self.tolerance:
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
              or (error + self.rebound) * copysign(1., self.turn) <= self.tolerance / 2):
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
        footprint = np.asarray(plan["footprint"])
        self.front = footprint[:, 0].max() + .03
        self.side = abs(footprint[:, 1]).max() + .03
        self.floor = floor_plane(points)
        if self.floor is None:
            raise RuntimeError("靠桌前未识别到地面")
        xyz = self.above_ground(points)
        inside = self.inside(xyz)
        top = inside & (abs(xyz[:, 2] - self.height) <= .04)
        distance = imu_edge_distance(self.outline, position)
        radii = np.linalg.norm(xyz[top, :2] - position, axis=1)
        if len(radii) < 14 or abs(np.min(radii) - distance) > TOLERANCE:
            raise RuntimeError("实时点云与计划桌沿不一致，请重新扫描")
        # Check the planned corridor before turning, using all accumulated returns.
        self.check_corridor(xyz, position, self.heading_error(position, 0.), distance)
        # Only objects already on this tabletop and its central support can
        # accompany the surface through the 2D monitor. Never exempt the volume.
        z = xyz[:, 2]
        on_top = (z > self.height + .04) & (z <= self.height + .25)
        post = (np.linalg.norm(xyz[:, :2] - self.center, axis=1) < .08) & (z < self.height)
        self.reference = cKDTree(xyz[inside & (on_top | post)])

    def above_ground(self, points):
        xyz = points.copy()
        xyz[:, 2] -= xyz[:, :2] @ self.floor[:2] + self.floor[2]
        return xyz[(xyz[:, 2] > .05) & (xyz[:, 2] < 1.8)]

    def inside(self, xyz):
        return np.all(xyz[:, :2] @ self.hull[:, :2].T + self.hull[:, 2] <= .03, axis=1)

    def heading_error(self, position, heading):
        forward, lateral = (self.center - position) @ rotation(heading)
        return atan2(lateral, forward)

    def check_corridor(self, xyz, position, heading, distance):
        xy = (xyz[:, :2] - position) @ rotation(heading)
        x, y = xy.T
        z = xyz[:, 2]
        # Check *all* returns before removing known surfaces. At table height
        # the ELF3 wrist reaches 21.5 cm from the lidar, plus 3 cm clearance.
        low = z < self.height - .05
        front = np.where(low, self.front, .245)
        side = np.where(low, self.side, .33)
        path = (x >= 0) & (x <= max(0., distance - TABLE_EDGE_DISTANCE) + front) & (abs(y) <= side)
        if path.any():
            i = np.flatnonzero(path)[0]
            raise RuntimeError(f"靠桌通道有障碍，前方 {x[i]:.2f} 米、高 {z[i]:.2f} 米")
        return xy

    def scan(self, points, position, heading, distance):
        xyz = self.above_ground(points)
        xy = self.check_corridor(xyz, position, heading, distance)
        z = xyz[:, 2]
        inside = self.inside(xyz)
        # Different viewpoints sample different parts of the confirmed plane.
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
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import LaserScan, PointCloud2
    from sensor_msgs_py.point_cloud2 import read_points_numpy
    from std_msgs.msg import UInt8
    from tf2_ros import Buffer, TransformException, TransformListener

    latest = None
    blocked = False
    monitor_ready = False

    def receive(message):
        nonlocal latest
        latest = message

    def status(message):
        nonlocal blocked, monitor_ready
        monitor_ready = True
        if message.data == 1:
            blocked = True

    table = plan["table"]
    target = np.asarray([*table["outline"], [table["x"], table["y"]]])
    controller = TableApproach()
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    feedback = StepFeedback(node)
    cloud = node.create_subscription(PointCloud2, "/cloud_registered", receive, qos_profile_sensor_data)
    obstacle = node.create_subscription(UInt8, APPROACH_STATUS, status, qos_profile_sensor_data)
    scan = node.create_publisher(LaserScan, APPROACH_SCAN, 1)
    velocity = node.create_publisher(Twist, APPROACH_COMMAND, 1)
    scene = None
    frames = deque()
    result["approach_phase"] = "正在复核桌沿和通道"
    deadline = time.monotonic() + timeout
    last = None
    try:
        while time.monotonic() < deadline:
            await asyncio.sleep(.005)
            check_control()
            if blocked:
                raise RuntimeError("靠桌避障已要求停车")
            now = node.get_clock().now().nanoseconds / 1e9
            if scene is not None and now - last > .2:
                raise RuntimeError("靠桌点云或里程计超过 200 毫秒未更新")
            message = latest
            if message is None or (scene is None and not feedback.ready()):
                continue
            stamp = Time.from_msg(message.header.stamp)
            seconds = stamp.nanoseconds / 1e9
            if last is not None and seconds <= last:
                continue
            if message.header.frame_id != "odom":
                raise RuntimeError("靠桌需要 odom 坐标系的配准点云")
            try:
                pose = buffer.lookup_transform("odom", "base_link", stamp).transform
                if scene is None:
                    offset = buffer.lookup_transform("odom", "map", stamp).transform
            except TransformException:
                continue
            xyz = read_points_numpy(message, field_names=["x", "y", "z"])
            xyz = xyz[np.isfinite(xyz).all(axis=1)]
            if not len(xyz):
                continue
            position = np.array([pose.translation.x, pose.translation.y])
            heading = yaw(pose.rotation)
            last = seconds
            grounded = feedback.grounded()
            if scene is None:
                frames.append((seconds, xyz))
                while len(frames) > 1 and seconds - frames[1][0] >= 1.:
                    frames.popleft()
                if seconds - frames[0][0] < 1. or not grounded:
                    continue
                # Freeze map -> odom at alignment. The rim can leave the lidar's
                # vertical field of view on the last few steps.
                geometry = target @ rotation(yaw(offset.rotation)).T + [offset.translation.x, offset.translation.y]
                xyz = np.concatenate([points for _, points in frames])
                frames.clear()
                scene = TableScene(plan, geometry, xyz, position)
                # Start the 200 ms watchdog here and reject frames captured during setup.
                last = node.get_clock().now().nanoseconds / 1e9
                monitor_ready = False
                result["approach_phase"] = "等待初始化后的实时点云"
                continue

            distance = imu_edge_distance(scene.outline, position)
            result["edge_distance"] = distance
            error = scene.heading_error(position, heading)
            result["heading_error_deg"] = degrees(error)
            ranges = scene.scan(xyz, position, heading, distance)
            laser = LaserScan(angle_min=-pi, angle_max=pi, angle_increment=pi/360,
                              scan_time=PERIOD, range_min=.2, range_max=12., ranges=ranges.tolist())
            laser.header.stamp = message.header.stamp
            laser.header.frame_id = "base_link"
            age = node.get_clock().now().nanoseconds / 1e9 - seconds
            if not 0 <= age <= .2:
                raise RuntimeError("靠桌点云时间异常")
            scan.publish(laser)
            command = Twist()
            if monitor_ready:
                command.linear.x, command.angular.z = controller.update(
                    seconds, distance, error, age, grounded)
                result["approach_phase"] = controller.phase
            check_control()
            velocity.publish(command)
            if controller.done:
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
