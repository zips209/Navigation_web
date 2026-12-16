"""Exercise the bootstrap contract with no ROS node or robot connection."""
import asyncio
from contextlib import asynccontextmanager
import json
from types import SimpleNamespace
from unittest.mock import AsyncMock

import httpx
import pytest

from plugins.bxi_table_grasp.gripper import GripperClient
from plugins.bxi_table_grasp.task import GraspTask


def task_for(tmp_path, info):
    def reply(request):
        assert request.url.path == "/info"
        assert request.headers["X-Shared-Key"] == "test-key"
        return httpx.Response(200, json=info)

    config = {"model_id": "demo", "robot_ip": "localhost", "bootstrap_port": 8089,
              "bxi": {"deployment_timeout_s": 1}, "delivery": True,
              "carry_preparation": True, "inference_url": "http://localhost"}
    return GraspTask(httpx.AsyncClient(transport=httpx.MockTransport(reply)), None,
                     config, "test-key", {"requests": {"stop": 17}}, tmp_path)


@pytest.mark.parametrize("carry,reason", [(False, "搬运模式"), (True, "顺序动作")])
def test_carry_requires_live_capabilities(tmp_path, carry, reason):
    task = task_for(tmp_path, {"active": True, "phase": "ready", "table_grasp_carry": carry})

    async def check():
        async with task.client:
            with pytest.raises(RuntimeError, match=reason):
                await task.wait_for_bootstrap()

    asyncio.run(check())


@pytest.mark.parametrize("outcome", ["arrived", "failed", "cancel", "handoff", "timeout", "verify_error"])
def test_demo_stops_gripper_on_arrival_or_termination(tmp_path, outcome):
    events = []
    state = dict(table_grasp_plugin=True, shadow=False, connection="disconnected",
                 running=False, model_ready=True, loaded_model_id="demo", robot={}, generation=0,
                 accepted_action_count=0)

    def reply(request):
        action = request.url.path.split("/")[-1]
        if action == "info":
            return httpx.Response(200, json=dict(active=True, phase="ready", table_grasp_carry=True,
                                                 table_grasp_carry_sequence=True))
        if action == "status":
            return httpx.Response(200, json=state)
        payload = json.loads(request.content)
        if action == "grasp-wrist":
            assert state["running"] and payload == {"image": "YQ=="}
            events.append("verify")
            if outcome == "verify_error":
                raise RuntimeError("验收服务中断")
            return httpx.Response(200, json={"occupied": True})
        events.append(action)
        if action == "connect":
            state.update(connection="connected", connection_id="demo", robot=dict(phase="ready", session_id="0"))
        elif action == "start":
            assert payload["task"] == "抓瓶子"
            state.update(running=True, accepted_action_count=1,
                         stable_grasp=dict(session_id="0", task_completed=True))
        elif action == "stop":
            state["running"] = False
            state["generation"] += 1
            state["robot"].update(phase="holding", session_id=str(state["generation"]))
        else:
            assert action == "carry" and payload["lower_arms"]
            assert payload["session_id"] == state["robot"]["session_id"]
            state["robot"]["carry_lower_done"] = True
        state["recent_commands"] = [dict(request_id=len(events), command=action, status="succeeded")]
        return httpx.Response(200, json={"request_id": len(events)})

    async def capture(config, side):
        assert side == "right"
        for stamp in range(1, 4):
            events.append("capture")
            yield {"jpeg": "YQ==", "stamp_ns": stamp}

    class Gripper:
        async def stop_control(self, connection, timeout):
            assert connection == "demo"
            events.append("stop_control")
            if outcome == "timeout":
                raise TimeoutError("停止未确认")

    class Navigation:
        gripper = Gripper()

        async def return_to_normal(self, session):
            assert session == "1" and state["robot"]["carry_lower_done"]
            events.append("normal")
            if outcome == "handoff":
                raise RuntimeError("交接失败")
            state["connection"] = "disconnected"
            state["robot"] = {}

        async def require_localized(self, map_id):
            assert map_id == "demo"

        async def wait_for_table(self):
            events.append("table")

        @asynccontextmanager
        async def handoff(self):
            events.append("handoff")
            yield

        @asynccontextmanager
        async def retreat_action(self, map_id):
            async def retreat(steps, report):
                assert events[-1] == "normal"
                events.append(f"retreat {steps}")
                report(steps, .3)
                return .3
            yield retreat

        async def run_delivery(self, target, on_retry):
            assert target == {"map_id": "demo", "goal": {"x": 2, "y": 3, "yaw": -.5}}
            events.append("delivery")
            on_retry()
            events.append("retry")
            if outcome == "cancel":
                raise asyncio.CancelledError
            if outcome == "failed":
                raise RuntimeError("导航未到达")

    async def run():
        config = dict(model_id="demo", policy_task="抓瓶子", qwen_timeout_s=1, attempt_timeout_s=1,
                      robot_ip="localhost", bootstrap_port=8089, inference_url="http://localhost",
                      bxi={"deployment_timeout_s": 1}, operations_timeout_s=1,
                      delivery={"map_id": "demo", "goal": {"x": 2, "y": 3, "yaw": -.5}},
                      carry_preparation={"retreat_steps": 2})
        result = {"requests": {}, "policy_task": "抓瓶子"}
        async with httpx.AsyncClient(transport=httpx.MockTransport(reply)) as client:
            task = GraspTask(client, Navigation(), config, "test", result, tmp_path, capture=capture)
            task.warm_prompt = AsyncMock()
            task.select_prompt = AsyncMock()
            if outcome == "arrived":
                await task.execute()
                assert result["stage"] == "complete" and result["decision"] == "success"
            else:
                error = asyncio.CancelledError if outcome == "cancel" else RuntimeError
                with pytest.raises(error):
                    await task.execute()
                assert result["stage"] != "complete"
        checks = 1 if outcome == "verify_error" else 3
        expected = ["table", "handoff", "connect", "start"] + ["capture", "verify"] * checks + ["stop"]
        if outcome == "verify_error":
            assert events == expected + ["stop_control"]
            assert result["gripper_stopped"] and result["delivery"]["status"] == "skipped"
            return
        expected.extend(["carry", "normal"])
        if outcome != "handoff":
            expected.extend(["retreat 2", "delivery", "retry"])
        assert events == expected + ["stop_control"]
        if outcome == "timeout":
            assert result["gripper_stop_error"] == "停止未确认" and "gripper_stopped" not in result
        else:
            assert result["gripper_stopped"]
        assert result["delivery"]["status"] == ("arrived" if outcome in ("arrived", "timeout") else "interrupted")
        assert not (tmp_path / "grasp_pose.json").exists()

    asyncio.run(run())


def test_cancel_during_connect_waits_for_owner_before_stopping(tmp_path):
    @asynccontextmanager
    async def handoff():
        yield

    async def run():
        started, resume = asyncio.Event(), asyncio.Event()

        async def connect(action, **payload):
            assert action == "connect"
            started.set()
            await resume.wait()
            return {"connection_id": "demo"}

        task = task_for(tmp_path, {"active": True, "phase": "ready"})
        task.config.update(delivery=None, skip_grasp=True, operations_timeout_s=1)
        task.skip_grasp = True
        task.check_standby = AsyncMock()
        task.navigation = SimpleNamespace(handoff=handoff, wait_for_table=AsyncMock(), gripper=AsyncMock())
        task.command = connect
        async with task.client:
            execution = asyncio.create_task(task.execute())
            await started.wait()
            execution.cancel()
            resume.set()
            with pytest.raises(asyncio.CancelledError):
                await execution
        task.navigation.gripper.stop_control.assert_awaited_once_with("demo", 1)

    asyncio.run(run())


def test_stop_waits_for_matching_connection():
    client = GripperClient.__new__(GripperClient)
    client.message = SimpleNamespace
    sent = []

    def publish(message):
        sent.append(message.data)
        owner = "stale" if len(sent) == 1 else message.data
        client.receive(SimpleNamespace(data=json.dumps(dict(connection_id=owner, phase="stopped"))))

    client.stop = SimpleNamespace(publish=publish)
    asyncio.run(client.stop_control("current", 1))
    assert sent == ["current", "current"]
