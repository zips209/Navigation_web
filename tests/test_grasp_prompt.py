import asyncio
from contextlib import asynccontextmanager
import json
from unittest.mock import AsyncMock

import httpx
import pytest

from plugins.bxi_table_grasp.prompt_service import choose_prompt
from plugins.bxi_table_grasp.task import GraspTask


@pytest.mark.parametrize("choice", [1, -1, 2, True])
def test_prompt_is_an_exact_option_from_three_views(choice):
    def ollama(request):
        body = json.loads(request.content)
        message, = body["messages"]
        assert message["images"] == ["H", "L", "R"]
        assert "0. 右手抓瓶子" in message["content"] and "1. 左手抓瓶子" in message["content"]
        assert "水瓶" in message["content"]
        assert "头部、左腕、右腕" in message["content"]
        assert "最容易抓稳并提起的物品和夹爪组合" in message["content"]
        assert "路径无遮挡" in message["content"] and "夹指有空间闭合" in message["content"]
        assert "优先选择排在前面" not in message["content"]
        assert body["format"]["properties"]["choice"]["enum"] == [0, 1]
        return httpx.Response(200, json={"message": {"content": json.dumps({"choice": choice})},
                                         "total_duration": 423000000, "load_duration": 5000000})

    async def run():
        config = dict(qwen_model="qwen", ollama_url="http://local", qwen_timeout_s=1)
        async with httpx.AsyncClient(transport=httpx.MockTransport(ollama)) as client:
            return await choose_prompt(client, config, {"task_options": ["右手抓瓶子", "左手抓瓶子"]},
                                       "水瓶", dict(right="R", left="L", head="H"))

    if type(choice) is int and choice == 1:
        assert asyncio.run(run()) == {"task": "左手抓瓶子", "choice": 1, "qwen_ms": 423, "load_ms": 5}
    else:
        with pytest.raises(ValueError, match="编号"):
            asyncio.run(run())


def test_demo_decides_once_per_run_and_reuses_task_on_retry(tmp_path):
    config = dict(model_id="default", follow_data_platform_model=True, policy_task="原始配置", target="水瓶",
                  robot_ip="robot", bootstrap_port=8089, inference_url="http://gpu",
                  qwen_timeout_s=1, attempt_timeout_s=1, bxi={"deployment_timeout_s": 1}, operations_timeout_s=1)
    starts, decisions = [], []

    async def run(model, prompt):
        state = dict(table_grasp_plugin=True, shadow=False, connection="disconnected", robot={},
                     running=False, generation=0, accepted_action_count=0, model_ready=True, loaded_model_id=model)
        warming = asyncio.Event()
        capture = AsyncMock(return_value=dict(head="H", left="L", right="R"))
        verdicts = iter(["failed", "success"])

        class Navigation:
            gripper = AsyncMock()

            async def wait_for_table(self):
                await asyncio.wait_for(warming.wait(), 1)

            @asynccontextmanager
            async def handoff(self):
                yield

        async def reply(request):
            action = request.url.path.split("/")[-1]
            if action == "grasp-model":
                return httpx.Response(200, json=dict(model_id=model, model_source="platform"))
            if action == "warmup":
                warming.set()
                # Even a slow warmup response must not block navigation or START.
                await asyncio.Event().wait()
            if action == "info":
                return httpx.Response(200, json=dict(active=True, phase="ready", profile_spec={"state_names": []}))
            if action == "status":
                return httpx.Response(200, json=state)
            body = json.loads(request.content)
            if action == "connect":
                state.update(connection="connected", connection_id="id", robot=dict(phase="ready", session_id="0"))
            elif action == "grasp-prompt":
                assert state["robot"]["phase"] == "ready"
                assert body == dict(model_id=model, target="水瓶", head="H", left="L", right="R")
                decisions.append(model)
                return httpx.Response(200, json=dict(task=prompt, choice=1, qwen_ms=400, load_ms=5))
            elif action == "start":
                starts.append((body["model_id"], body["task"]))
                state.update(running=True, accepted_action_count=state["accepted_action_count"] + 1,
                             stable_grasp=dict(session_id=state["robot"]["session_id"], task_completed=True))
            else:
                assert action == "stop"
                state["generation"] += 1
                state.update(running=False, robot=dict(phase="holding", session_id=str(state["generation"])))
            rid = state["generation"] + len(starts)
            state["recent_commands"] = [dict(request_id=rid, command=action, status="succeeded")]
            return httpx.Response(202, json=dict(request_id=rid))

        async def verify(*args):
            return dict(decision=next(verdicts), reason="mock")

        result = {"requests": {}}
        frame = dict(jpeg="YWJj", stamp_ns=1)
        async with httpx.AsyncClient(transport=httpx.MockTransport(reply)) as client:
            task = GraspTask(client, Navigation(), config, "test", result, tmp_path, capture_prompt=capture,
                             capture=AsyncMock(return_value=dict(head=frame, right=frame)), verifier=verify)
            await asyncio.wait_for(task.execute(), 2)
        capture.assert_awaited_once_with(config)
        assert result["policy_task"] == prompt and result["attempt"] == 2
        assert result["prompt"]["qwen_ms"] == 400 and result["stage"] == "complete"

    asyncio.run(run("dual", "左手抓瓶子"))
    asyncio.run(run("single", "右手抓瓶子"))
    assert starts == [("dual", "左手抓瓶子")] * 2 + [("single", "右手抓瓶子")] * 2
    assert decisions == ["dual", "single"] and config["policy_task"] == "原始配置"
