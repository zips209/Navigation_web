"""Session-scoped gripper handoff and release, independent of inference."""
import asyncio
import json
import time

from .navigation import NORMAL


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
