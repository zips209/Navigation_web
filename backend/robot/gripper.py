"""Session-scoped gripper handoff and release, independent of inference."""
import asyncio
import json
import time

from backend.config import load_workflow
from .modes import NORMAL


class GripperClient:
    def __init__(self, adapter):
        from std_msgs.msg import String
        node = adapter.ownership.node
        self.adapter = adapter
        self.message = String
        self.handoff = node.create_publisher(String, "/bxi/gripper/hold_for_normal", 1)
        self.stop = node.create_publisher(String, "/bxi/gripper/stop_control", 1)
        self.latest = (0., {})
        self.subscription = node.create_subscription(String, "/bxi/gripper/status", self.receive, 1)

    def receive(self, message):
        self.latest = time.monotonic(), json.loads(message.data)

    def normal(self):
        with self.adapter.lock:
            gait = self.adapter.gait
            return (gait and gait["name"] == NORMAL and not gait["in_transition"]
                    and time.monotonic() - self.adapter.gait_received < 2.)

    def phase(self, session):
        stamp, status = self.latest
        if status.get("session_id") != session or time.monotonic() - stamp >= 2.:
            return None
        if status["phase"] == "fault":
            raise RuntimeError(status["error"] or "夹爪控制中断")
        return status["phase"]

    def require_holding(self, session):
        if not self.normal() or self.phase(session) != "holding":
            raise RuntimeError("搬运期间正常步态或夹爪保持状态中断")

    async def hold_for_normal(self, session, timeout):
        self.handoff.publish(self.message(data=session))
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if self.normal() and self.phase(session) == "holding":
                return
            await asyncio.sleep(.05)
        raise TimeoutError("等待正常步态和夹爪交接超时")

    async def stop_control(self, connection, timeout):
        # STOP rotates the inference session. The connection owns all its attempts.
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self.stop.publish(self.message(data=connection))
            await asyncio.sleep(.1)
            _, status = self.latest
            if status.get("connection_id") == connection and status.get("phase") == "stopped":
                return
        raise TimeoutError("未收到本次夹爪控制停止回执")

    async def wait_for_blocked(self, side, duration):
        from pathlib import Path
        import yaml
        from communication.msg import CANFDPacket
        from rclpy.qos import qos_profile_sensor_data

        calibration = yaml.safe_load(Path("/opt/bxi/config/calibration.yaml").read_text())["gripper"]
        bus = 5 if side == "left" else 6
        index = calibration["buses"].index(bus)
        closed = calibration["closed_rad"][index]
        span = calibration["open_rad"][index] - closed
        detector = ClosureFeedback(duration)
        node = self.adapter.ownership.node

        def opening(data):
            return (int.from_bytes(data, "big") * 25 / 65535 - 12.5 - closed) / span

        def command(msg):
            frame = msg.frame
            if msg.bus == bus and (frame.can_id & 0x7ff) == 1 and frame.len == 8:
                data = bytes(frame.data)
                if data[:7] != b'\xff' * 7:
                    detector.command(time.monotonic(), opening(data[:2]))
                elif data[-1] != 0xfc:  # Periodic enable frames preserve the target.
                    detector.command(time.monotonic(), None)

        def feedback(msg):
            frame = msg.frame
            if msg.bus == bus and (frame.can_id & 0x7ff) == 17 and frame.len == 8 and (frame.data[0] & 0x0f) == 1:
                detector.feedback(time.monotonic(), opening(frame.data[1:3]))

        tx = node.create_subscription(CANFDPacket, "/canfd_packet/tx", command, qos_profile_sensor_data)
        try:
            rx = node.create_subscription(CANFDPacket, "/canfd_packet/rx", feedback, qos_profile_sensor_data)
            try:
                while detector.evidence is None:
                    await asyncio.sleep(.02)
                return detector.evidence
            finally:
                node.destroy_subscription(rx)
        finally:
            node.destroy_subscription(tx)


class ClosureFeedback:
    def __init__(self, duration):
        config = load_workflow()["grasp"]
        self.closed_target = config["closed_target_fraction"]
        self.blocked_gap = config["blocked_gap_fraction"]
        self.duration = duration
        self.target = self.last_command = self.last_feedback = self.since = self.evidence = None

    def command(self, now, target):
        if target is None or target > self.closed_target or self.last_command is None or now - self.last_command > .3:
            self.since = None
        self.target, self.last_command = target, now

    def feedback(self, now, opening):
        if self.last_feedback is None or now - self.last_feedback > .3:
            self.since = None
        self.last_feedback = now
        if (self.target is None or self.target > self.closed_target or now - self.last_command > .3
                or opening - self.target <= self.blocked_gap):
            self.since = None
        elif self.since is None:
            self.since = now
        elif now - self.since >= self.duration:
            self.evidence = dict(target=self.target, opening=opening, blocked_s=now - self.since)
