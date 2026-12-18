"""Align with the table and approach it in odom after Nav2 arrives."""
import asyncio
from collections import deque
from math import atan2, copysign, degrees, radians
import time

import numpy as np
from backend.config import load_workflow

from backend.demo.table_detection import imu_edge_distance
from backend.robot.perception.geometry import rotation, yaw
from .step_feedback import StepFeedback



# Navigation gateway divides positive x by 1.2. ELF3 at 0.225 continues
# about 9.6 cm after zero in the flat-floor simulation (head lidar origin).
GATEWAY_COMMAND = "/cmd_vel_safe"
RUNOUT = .096
# Fit to ELF3 flat-floor starts at 0.27–0.28 m/s. After a 1 s pulse the
# torso can rebound 2 cm. At 1.2 s it continues forward about 3–5 cm.
STARTUP_OFFSET = .29
STEP_REBOUND = .02
PERIOD = .05
MAX_AGE = .2


class Approach:
    def __init__(self, correction=False, *, target=None, max_distance=None):
        self.correction = correction
        config = load_workflow()["approach"]
        self.forward = config["step_speed_mps" if correction else "forward_speed_mps"]
        self.target = config["target_edge_distance_m"] if target is None else target
        self.max_distance = config["max_edge_distance_m"] if max_distance is None else max_distance
        self.started = None
        self.walking = False
        self.history = deque()
        self.stopped = None
        self.done = False

    def update(self, stamp, distance, age, grounded):
        self.history.append((stamp, distance))
        while len(self.history) > 1 and stamp - self.history[0][0] > .35:
            self.history.popleft()
        start, initial = self.history[0]
        speed = max(0., (initial-distance)/(stamp-start)) if stamp > start else 0.
        now = stamp + age
        if self.started is None:
            self.started = now
            if distance <= self.max_distance:
                self.stopped = now
        if self.stopped is None:
            self.walking = self.walking or not grounded
            runout = RUNOUT
            if not self.walking:
                # Torso lean precedes the first footfall. A short correction
                # can spring back even when the IMU briefly crosses the target.
                rebound = STEP_REBOUND if self.correction else 0.
                estimate = self.forward * (now - self.started) - STARTUP_OFFSET
                runout = min(RUNOUT, max(-rebound, estimate))
            if distance > self.target + runout + speed * (age + PERIOD/2):
                return self.forward
            self.stopped = now
        if (stamp - self.stopped >= .8 and grounded and stamp - start >= .25
                and np.ptp([d for _, d in self.history]) < .015):
            self.done = True
        return 0.


class TableApproach:
    """Turn, settle, walk straight and recheck against the same table center."""

    def __init__(self):
        config = load_workflow()["approach"]
        self.target = config["target_edge_distance_m"]
        self.min_distance = config["min_edge_distance_m"]
        self.max_distance = config["max_edge_distance_m"]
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
                speed = self.drive.update(stamp, distance, age, grounded)
                if self.drive.done and abs(error) <= self.tolerance and distance > self.max_distance:
                    self.drive = Approach(correction=True, target=self.target, max_distance=self.max_distance)
                    speed = self.drive.update(stamp, distance, age, grounded)
                self.phase = "正在确认停稳"
                if speed:
                    self.phase = "向前补走" if self.drive.correction else "直线接近"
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
                self.drive = Approach(target=self.target, max_distance=self.max_distance)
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
    def __init__(self, geometry):
        self.outline = geometry[:-1, :2]
        self.center = geometry[-1, :2]

    def heading_error(self, position, heading):
        forward, lateral = (self.center - position) @ rotation(heading)
        return atan2(lateral, forward)


async def approach_table(node, plan, check_control, result, timeout):
    from geometry_msgs.msg import Twist
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from rclpy.time import Time
    from sensor_msgs.msg import PointCloud2
    from sensor_msgs_py.point_cloud2 import read_points_numpy
    from tf2_ros import Buffer, TransformException, TransformListener

    # Keep only the live window. A newer cloud may arrive before its matching TF.
    clouds = deque(maxlen=round(MAX_AGE / PERIOD))
    waiting_for_data = False

    def receive(message):
        stamp = Time.from_msg(message.header.stamp)
        clouds.append((stamp.nanoseconds / 1e9, stamp, message))

    table = plan["table"]
    target = np.asarray([*table["outline"], [table["x"], table["y"]]])
    controller = TableApproach()
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    feedback = StepFeedback(node)
    cloud = node.create_subscription(PointCloud2, "/cloud_registered", receive,
                                     QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
    # Nav2 has finished the alignment goal. Drive this segment through the gateway directly.
    velocity = node.create_publisher(Twist, GATEWAY_COMMAND, 1)
    scene = None
    last = None

    def wait_for_data():
        nonlocal waiting_for_data
        if not waiting_for_data:
            velocity.publish(Twist())
            controller.reset()
            waiting_for_data = True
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
            if np.isfinite(xyz).all(axis=1).any():
                return seconds, pose, offset

    result["approach_phase"] = "等待靠桌定位和落脚"
    deadline = time.monotonic() + timeout
    try:
        while time.monotonic() < deadline:
            await asyncio.sleep(.005)
            check_control()
            if scene is None and not feedback.ready():
                continue
            frame = latest_frame()
            if frame is None:
                if scene is not None and node.get_clock().now().nanoseconds / 1e9 - last > MAX_AGE:
                    wait_for_data()
                continue
            seconds, pose, offset = frame
            position = np.array([pose.translation.x, pose.translation.y])
            heading = yaw(pose.rotation)
            last = seconds
            grounded = feedback.grounded()
            if scene is None:
                if not grounded:
                    continue
                # Freeze map -> odom at alignment, before the rim leaves the lidar view.
                geometry = target @ rotation(yaw(offset.rotation)).T + [offset.translation.x, offset.translation.y]
                scene = TableScene(geometry)
                continue

            distance = imu_edge_distance(scene.outline, position)
            result["edge_distance"] = distance
            error = scene.heading_error(position, heading)
            result["heading_error_deg"] = degrees(error)
            age = node.get_clock().now().nanoseconds / 1e9 - seconds
            if not 0 <= age <= MAX_AGE:
                wait_for_data()
                continue
            waiting_for_data = False
            command = Twist()
            command.linear.x, command.angular.z = controller.update(seconds, distance, error, age, grounded)
            result["approach_phase"] = controller.phase
            check_control()
            if not 0 <= node.get_clock().now().nanoseconds / 1e9 - seconds <= MAX_AGE:
                wait_for_data()
                continue
            velocity.publish(command)
            if controller.done:
                near, far = controller.min_distance, controller.max_distance
                if not near <= distance <= far:
                    result["approach_warning"] = (
                        f"停稳后距桌沿 {distance * 100:.1f} 厘米，超出 {near * 100:.0f}～{far * 100:.0f} 厘米范围，继续抓取")
                return scene.outline
        raise TimeoutError("等待靠桌点云、落脚反馈或到达超时")
    finally:
        try:
            if scene is not None:
                velocity.publish(Twist())
                await asyncio.sleep(.1)
        finally:
            node.destroy_publisher(velocity)
            node.destroy_subscription(cloud)
            feedback.close()
            listener.unregister()
