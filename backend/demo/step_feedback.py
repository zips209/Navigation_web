"""Estimate backward footfalls from measured lower-body joints and torso IMU."""

from pathlib import Path
from threading import Lock
import time
from xml.etree import ElementTree

import numpy as np
from scipy.spatial.transform import Rotation


def numbers(element, attribute, default):
    return np.fromstring(element.get(attribute, default), sep=" ")


class FootKinematics:
    def __init__(self, urdf=None, feet_xml=None):
        if urdf is None or feet_xml is None:
            from ament_index_python.packages import get_package_share_directory
            data = Path(get_package_share_directory("bxi_example_py_elf3")) / "data"
            urdf = urdf or data / "urdf/elf3.urdf"
            feet_xml = feet_xml or data / "mujoco_simulation/elf3.xml"
        joints = {joint.find("child").get("link"): joint for joint in ElementTree.parse(urdf).iter("joint")}
        bodies = {body.get("name"): body for body in ElementTree.parse(feet_xml).iter("body")}
        self.legs = []
        for side in ("l", "r"):
            foot = f"{side}_ankle_x_link"
            capsules = []
            for geom in bodies[foot].findall("geom"):
                if geom.get("class") != "foot_capsule":
                    continue
                q = numbers(geom, "quat", "1 0 0 0")
                half_axis = Rotation.from_quat(np.roll(q, -1)).apply([0., 0., numbers(geom, "size", "0 0")[1]])
                center = numbers(geom, "pos", "0 0 0")
                capsules.extend((center-half_axis, center+half_axis))
            chain = []
            while foot != "torso_link":
                joint = joints[foot]
                origin = joint.find("origin")
                xyz = numbers(origin, "xyz", "0 0 0")
                orientation = Rotation.from_euler("xyz", numbers(origin, "rpy", "0 0 0"))
                axis = numbers(joint.find("axis"), "xyz", "0 0 1")
                chain.append((joint.get("name"), xyz, orientation, axis))
                foot = joint.find("parent").get("link")
            self.legs.append((list(reversed(chain)), np.array(capsules)))

    def relative_feet(self, positions, imu):
        torso = Rotation.from_quat(imu)
        forward = torso.apply([1., 0., 0.])
        forward[2] = 0.
        forward /= np.linalg.norm(forward)
        foot_positions = []
        for chain, sole in self.legs:
            offset = np.zeros(3)
            rotation = torso
            for name, length, origin, axis in chain:
                offset += rotation.apply(length)
                rotation = rotation * origin * Rotation.from_rotvec(axis * positions[name])
            sole_height = (rotation.apply(sole) + offset)[:, 2].min()
            foot_positions.append((float(offset @ forward), sole_height))
        return np.subtract(*foot_positions)


class BackwardLandings:
    # Hysteresis separates the lifted foot from stance vibration. A counted
    # landing also needs a backward change relative to the supporting foot.
    lift_m = .008
    land_m = .004
    rearward_m = .015

    def __init__(self, relative):
        self.ground_x, self.ground_z = relative
        self.swing = 0
        self.count = 0

    def update(self, relative):
        dx, height = relative
        height -= self.ground_z
        if self.swing:
            if self.swing * height <= self.land_m:
                if self.swing * (dx - self.ground_x) <= -self.rearward_m:
                    self.count += 1
                self.swing = 0
                self.ground_x = dx
        elif abs(height) >= self.lift_m:
            self.swing = 1 if height > 0 else -1
        elif abs(height) <= self.land_m:
            self.ground_x = dx
        return self.count

    def in_backward_swing(self, relative):
        return self.swing * (relative[0] - self.ground_x) <= -self.rearward_m


class StepFeedback:
    def __init__(self, node):
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from sensor_msgs.msg import Imu, JointState

        self.node = node
        self.feet = FootKinematics()
        self.lock = Lock()
        self.imu = None
        self.counter = None
        self.latest = None
        self.stamp_ns = 0
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.subs = (
            node.create_subscription(Imu, "/hardware/imu_data", self._imu, qos),
            node.create_subscription(JointState, "/hardware/joint_states", self._joints, qos),
        )

    def _imu(self, message):
        q = message.orientation
        value = np.array([q.x, q.y, q.z, q.w])
        if .9 <= np.linalg.norm(value) <= 1.1:
            self.imu = (time.monotonic(), value)

    def _joints(self, message):
        imu = self.imu
        now = time.monotonic()
        stamp = message.header.stamp
        stamp_ns = stamp.sec * 10**9 + stamp.nanosec
        if imu is None or now - imu[0] > .5 or stamp_ns - self.stamp_ns < 20_000_000:
            return
        self.stamp_ns = stamp_ns
        try:
            relative = self.feet.relative_feet(dict(zip(message.name, message.position)), imu[1])
        except (KeyError, ValueError):
            return
        if not np.isfinite(relative).all():
            return
        with self.lock:
            self.latest = (now, relative)
            if self.counter:
                self.counter.update(relative)

    def ready(self):
        with self.lock:
            return self.latest is not None and time.monotonic() - self.latest[0] <= .5

    def grounded(self):
        with self.lock:
            if self.latest is None or time.monotonic() - self.latest[0] > .5:
                raise RuntimeError("关节或 IMU 反馈中断，无法确认靠桌落脚")
            return abs(self.latest[1][1]) < BackwardLandings.lift_m

    def start(self):
        with self.lock:
            self.counter = BackwardLandings(self.latest[1])

    def status(self):
        with self.lock:
            if time.monotonic() - self.latest[0] > .5:
                raise RuntimeError("关节或 IMU 反馈中断，无法确认后退落脚")
            return self.counter.count, self.counter.in_backward_swing(self.latest[1])

    def close(self):
        for subscription in self.subs:
            self.node.destroy_subscription(subscription)
