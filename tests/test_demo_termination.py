import asyncio
from types import SimpleNamespace
from unittest.mock import AsyncMock

import pytest

from backend.demo.workflow import GraspTask


@pytest.mark.parametrize("terminate_at", ["connect", "prompt", "start", "carry", "normal"])
def test_operator_termination_finishes_retraction_before_gripper_cleanup(terminate_at):
    async def run():
        events = []
        state = dict(connection_id="demo", robot=dict(session_id="a", phase="ready"), generation=0,
                     model_ready=True, loaded_model_id="model", accepted_action_count=0, running=False)

        async def command(action, **kwargs):
            events.append(action)
            if action == "stop":
                state.update(generation=1, running=False, robot=dict(session_id="b", phase="holding"))
            elif action == "start":
                state.update(running=True, accepted_action_count=1)
            elif action == "carry":
                assert kwargs["session_id"] == "b" and kwargs["lower_arms"]
                state["robot"]["carry_lower_done"] = True
            return state

        async def connect():
            events.append("connect")
            task.result["connection_id"] = "demo"
            return state

        async def prompt():
            events.append("prompt")
            if terminate_at == "prompt":
                await asyncio.Event().wait()

        async def normal(session):
            assert session == "b" and state["robot"]["carry_lower_done"]
            events.append("normal")

        async def stop(connection, timeout):
            events.append("release")

        nav = SimpleNamespace(gripper=SimpleNamespace(stop_control=stop), return_to_normal=normal,
                              require_localized=AsyncMock())
        config = dict(inference_url="http://test", delivery=dict(map_id="demo"),
                      operations_timeout_s=1)
        task = GraspTask(None, nav, config, "", dict(policy_task="抓瓶子"), None,
                         cancel_requested=lambda: terminate_at in events)
        task.check_standby = AsyncMock()
        task.connect_at_table = connect
        task.select_prompt = prompt
        task.status = AsyncMock(return_value=state)
        task.command = command
        if terminate_at in ("carry", "normal"):
            task.skip_grasp = True
        with pytest.raises(asyncio.CancelledError):
            await asyncio.wait_for(task.execute(), 2)
        assert events[-4:] == ["stop", "carry", "normal", "release"]
        assert events.count("carry") == 1 and task.result["normal_confirmed"]
        assert ("start" in events) == (terminate_at == "start")

    asyncio.run(run())


def test_start_waits_until_previous_worker_job_finishes():
    async def run():
        state = dict(connection_id="demo", robot=dict(session_id="b"), generation=1, accepted_action_count=0,
                     model_ready=True, loaded_model_id="model")
        config = dict(inference_url="http://test", operations_timeout_s=1)
        task = GraspTask(None, None, config, "", dict(policy_task="抓瓶子"), None)
        task.status = AsyncMock(side_effect=[dict(state, model_busy=True), dict(state, model_busy=False)])
        task.wait_for_grasp = AsyncMock(return_value={"blocked_s": 1})

        async def command(action, **kwargs):
            assert task.status.await_count == 2
            if action == "stop":
                return dict(state, generation=2, robot=dict(session_id="c", phase="holding"))
            return state

        task.command = command
        await task.grasp_until_verified(state)

    asyncio.run(run())
