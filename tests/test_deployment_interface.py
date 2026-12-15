"""Exercise the bootstrap contract with no ROS node or robot connection."""
import asyncio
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
