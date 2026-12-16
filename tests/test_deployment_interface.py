"""Exercise the bootstrap contract with no ROS node or robot connection."""
import asyncio
from contextlib import asynccontextmanager
import json

import httpx
import pytest

from plugins.bxi_table_grasp.capture import grasp_pose
from plugins.bxi_table_grasp.task import GraspTask


def task_for(tmp_path, info):
    def reply(request):
        assert request.url.path == "/info"
        assert request.headers["X-Shared-Key"] == "test-key"
        return httpx.Response(200, json=info)

    async def capture(config, connection, session, stop_id, *, pose_only):
        assert pose_only
        return grasp_pose({"connection_id": connection, "session_id": session,
                           "last_command": {"request_id": stop_id}, "state": list(range(31)) + [.2, .7],
                           "joint_mono": 1, "gripper_mono": [1, 1]}, 42)

    config = {"model_id": "demo", "robot_ip": "localhost", "bootstrap_port": 8089,
              "bxi": {"deployment_timeout_s": 1}, "delivery": True,
              "carry_preparation": True, "inference_url": "http://localhost"}
    return GraspTask(httpx.AsyncClient(transport=httpx.MockTransport(reply)), None,
                     config, "test-key", {"requests": {"stop": 17}}, tmp_path, capture=capture)


def test_pose_uses_negotiated_order(tmp_path):
    names = [f"joint_{k}" for k in reversed(range(31))] + ["left", "right"]
    task = task_for(tmp_path, {"active": True, "phase": "ready", "table_grasp_carry": True,
                               "table_grasp_carry_sequence": True, "profile_spec": {"state_names": names}})

    async def record():
        async with task.client:
            await task.wait_for_bootstrap()
            await task.record_grasp_pose(("connection", "session", 1))

    asyncio.run(record())
    pose = json.loads((tmp_path / "grasp_pose.json").read_text())
    assert pose["joints_rad"] == dict(zip(names[:-2], range(31)))
    assert pose["gripper_open_fraction"] == {"left": .2, "right": .7}
    assert pose["stop_request_id"] == 17 and "state" not in pose


@pytest.mark.parametrize("carry,reason", [(False, "搬运模式"), (True, "顺序动作")])
def test_carry_requires_live_capabilities(tmp_path, carry, reason):
    task = task_for(tmp_path, {"active": True, "phase": "ready", "table_grasp_carry": carry})

    async def check():
        async with task.client:
            with pytest.raises(RuntimeError, match=reason):
                await task.wait_for_bootstrap()

    asyncio.run(check())


@pytest.mark.parametrize("arrived", [True, False])
def test_demo_opens_grippers_only_after_normal_delivery(tmp_path, arrived):
    events = []
    state = dict(table_grasp_plugin=True, shadow=False, connection="disconnected",
                 running=False, model_ready=False, robot={}, generation=0)

    def reply(request):
        action = request.url.path.split("/")[-1]
        if action == "info":
            return httpx.Response(200, json=dict(active=True, phase="ready", table_grasp_carry=True,
                                                 table_grasp_carry_sequence=True, profile_spec={"state_names": []}))
        if action == "status":
            return httpx.Response(200, json=state)
        payload = json.loads(request.content)
        events.append(action)
        if action == "connect":
            state.update(connection="connected", connection_id="demo", robot=dict(phase="ready", session_id="0"))
        elif action == "stop":
            state["generation"] += 1
            state["robot"].update(phase="holding", session_id=str(state["generation"]))
        else:
            assert action == "carry" and payload["lower_arms"]
            assert payload["session_id"] == state["robot"]["session_id"]
            state["robot"]["carry_lower_done"] = True
        state["recent_commands"] = [dict(request_id=len(events), command=action, status="succeeded")]
        return httpx.Response(200, json={"request_id": len(events)})

    class Gripper:
        async def open(self, session, timeout):
            assert session == "1"
            events.append("open")

    class Navigation:
        gripper = Gripper()

        async def return_to_normal(self, session):
            assert session == "1" and state["robot"]["carry_lower_done"]
            events.append("normal")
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
            if not arrived:
                raise RuntimeError("导航未到达")

    async def run():
        config = dict(skip_grasp=True, model_id="unused", follow_data_platform_model=True,
                      robot_ip="localhost", bootstrap_port=8089, inference_url="http://localhost",
                      bxi={"deployment_timeout_s": 1}, operations_timeout_s=1,
                      delivery={"map_id": "demo", "goal": {"x": 2, "y": 3, "yaw": -.5}},
                      carry_preparation={"retreat_steps": 2})
        result = {"requests": {}}
        async with httpx.AsyncClient(transport=httpx.MockTransport(reply)) as client:
            task = GraspTask(client, Navigation(), config, "test", result, tmp_path, capture=None, verifier=None)
            if not arrived:
                with pytest.raises(RuntimeError, match="导航未到达"):
                    await task.execute()
                assert "open" not in events and result["delivery"]["status"] == "interrupted"
                return
            await task.execute()
        assert result["stage"] == "complete" and result["decision"] == "skipped"
        assert result["delivery"]["status"] == "opened"
        assert events == ["table", "handoff", "connect", "stop", "carry", "normal", "retreat 2",
                          "delivery", "open"]

    asyncio.run(run())
