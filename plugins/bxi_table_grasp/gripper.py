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
        self.release = node.create_publisher(String, "/bxi/gripper/open", 1)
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

    async def open(self, session, timeout):
        self.require_holding(session)
        with self.adapter.lock:
            control = self.adapter.control_state
            if self.adapter.estop_active or control.get("manual") or control.get("stick_active"):
                raise RuntimeError("急停或手柄接管，未打开夹爪")
            self.release.publish(self.message(data=session))
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            phase = self.phase(session)
            if not self.normal() or not phase:
                raise RuntimeError("开爪期间正常步态或夹爪反馈中断")
            if phase == "opened":
                return
            await asyncio.sleep(.05)
        raise TimeoutError("等待双夹爪打开超时")
