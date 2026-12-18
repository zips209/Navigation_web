import asyncio
from contextlib import asynccontextmanager
import json
from unittest.mock import AsyncMock

import httpx
import pytest

from backend.demo.prompt_service import choose_prompt, wrist_occupied
from backend.demo.workflow import GraspTask, grasp_wrist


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


def test_demo_uses_resident_model_and_uses_selected_gripper_feedback(tmp_path, monkeypatch):
    config = dict(model_id="default", follow_data_platform_model=True, policy_task="原始配置", target="水瓶",
                  robot_ip="elf3-49.local", bootstrap_port=8089, inference_url="http://gpu:18088",
                  qwen_timeout_s=1, attempt_timeout_s=1, bxi={"deployment_timeout_s": 1}, operations_timeout_s=1)
    starts, decisions = [], []
    addresses = iter(["192.168.2.126", "192.168.2.127"])
    def resolve(host):
        assert host == "elf3-49.local"
        return next(addresses)
    monkeypatch.setattr("socket.gethostbyname", resolve)

    async def run(model, prompt):
        state = dict(table_grasp_plugin=True, shadow=False, connection="disconnected", robot={},
                     running=False, generation=0, accepted_action_count=0, model_ready=True, loaded_model_id=model)
        ip = "192.168.2.126" if model == "dual" else "192.168.2.127"
        events = []
        capture = AsyncMock(return_value=dict(head="H", left="L", right="R"))
        side = "left" if model == "dual" else "right"

        class Navigation:
            gripper = AsyncMock()

            async def navigate_to_table(self):
                return None

            async def approach_table(self, arrival):
                assert events == ["status"]
                events.append("at_table")

            @asynccontextmanager
            async def handoff(self):
                yield

        async def reply(request):
            action = request.url.path.split("/")[-1]
            events.append(action)
            if action == "info":
                assert request.url.host == ip
                return httpx.Response(200, json=dict(active=True, phase="ready", profile_spec={"state_names": []}))
            assert request.url.port == 18088
            if action == "status":
                return httpx.Response(200, json=state)
            body = json.loads(request.content)
            if action == "connect":
                assert events == ["status", "at_table", "status", "info", "connect"]
                assert body == {"robot_ip": ip, "bootstrap_port": 8089}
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

        evidence = dict(target=0, opening=.2, blocked_s=1)
        Navigation.gripper.wait_for_blocked.return_value = evidence

        result = {"requests": {}}
        async with httpx.AsyncClient(transport=httpx.MockTransport(reply)) as client:
            task = GraspTask(client, Navigation(), config, "test", result, tmp_path, capture_prompt=capture)
            await asyncio.wait_for(task.execute(), 2)
        capture.assert_awaited_once_with(config)
        assert result["model_id"] == model and result["model_source"] == "server"
        Navigation.gripper.wait_for_blocked.assert_awaited_once_with(side, 1)
        assert result["decision"] == "success" and result["evidence"] == {side: evidence}
        assert result["policy_task"] == prompt and result["attempt"] == 1
        assert result["prompt"]["qwen_ms"] == 400 and result["stage"] == "complete"

    asyncio.run(run("dual", "左手抓瓶子"))
    asyncio.run(run("single", "右手抓瓶子"))
    assert starts == [("dual", "左手抓瓶子")] + [("single", "右手抓瓶子")]
    assert decisions == ["dual", "single"] and config["policy_task"] == "原始配置"


@pytest.mark.parametrize("task,side", [
    ("Pick up the grape juice can with the left gripper.", "left"),
    ("Pick up the Ganten water bottle with the right gripper.", "right"),
    ("抓起物品", "right"),
])
def test_grasp_wrist(task, side):
    assert grasp_wrist(task) == side


def test_qwen_sees_only_one_wrist_and_returns_a_boolean():
    def infer(request):
        payload = json.loads(request.content)
        message, = payload["messages"]
        assert message["images"] == ["wrist"]
        assert "夹指内侧之间有没有物体" in message["content"]
        assert payload["format"]["properties"] == {"occupied": {"type": "boolean"}}
        assert payload.get("keep_alive") != 0
        return httpx.Response(200, json={"message": {"content": '{"occupied":true}'}})

    async def run():
        config = dict(qwen_model="qwen", ollama_url="http://local", qwen_timeout_s=1)
        async with httpx.AsyncClient(transport=httpx.MockTransport(infer)) as client:
            assert await wrist_occupied(client, config, "wrist")

    asyncio.run(run())


def test_feedback_check_does_not_block_status_and_cancels_on_session_change(tmp_path):
    async def run():
        waiting, closed = asyncio.Event(), asyncio.Event()

        async def verify(side, duration):
            waiting.set()
            try:
                await asyncio.Event().wait()
            finally:
                closed.set()

        async def reply(request):
            assert waiting.is_set()
            return httpx.Response(200, json={**state, "generation": 2})

        state = dict(table_grasp_plugin=True, connection="connected", connection_id="a",
                     robot={"session_id": "session"}, generation=1, running=True, model_ready=True,
                     accepted_action_count=1)
        config = dict(model_id="demo", inference_url="http://gpu", attempt_timeout_s=5, qwen_timeout_s=5)
        async with httpx.AsyncClient(transport=httpx.MockTransport(reply)) as client:
            nav = AsyncMock()
            nav.gripper.wait_for_blocked.side_effect = verify
            task = GraspTask(client, nav, config, "test", {"wrist": "right"}, tmp_path)
            with pytest.raises(RuntimeError, match="会话改变"):
                await asyncio.wait_for(task.wait_for_attempt(state, ("a", "session", 1), 0), 1)
        assert closed.is_set()

    asyncio.run(run())


def test_retry_keeps_prompt_but_restarts_verification(tmp_path):
    async def run():
        task = GraspTask(None, None, {"inference_url": "http://gpu", "model_id": "m"},
                         "test", {"policy_task": "左手抓瓶子"}, tmp_path)
        def state(generation):
            return dict(connection_id="c", generation=generation, accepted_action_count=generation,
                        robot=dict(session_id=str(generation), phase="holding"))

        async def attempt(owned, actions_before):
            assert task.result["wrist"] == "left"
            assert task.result["policy_task"] == "左手抓瓶子"
            if actions_before == 0:
                return state(1), None
            return state(2), {"blocked_s": 1}

        task.grasp_once = attempt
        assert await task.grasp_until_verified(state(0)) == ("c", "2", 2)
        assert task.result["attempt"] == 2

    asyncio.run(run())


@pytest.mark.parametrize("interruption", ["open_command", "reached", "gap", "missing_commands"])
def test_closure_requires_continuous_commands_and_feedback(interruption):
    from backend.robot.gripper import ClosureFeedback

    detector = ClosureFeedback(1)
    for tick in range(21):
        now = tick / 10
        if interruption == "gap" and 5 <= tick <= 9:
            continue
        if interruption != "missing_commands" or not 5 <= tick <= 9:
            detector.command(now, .5 if interruption == "open_command" and tick == 9 else 0.)
        detector.feedback(now, 0. if interruption == "reached" and tick == 9 else .2)
        if tick < 20:
            assert detector.evidence is None
    assert detector.evidence == dict(target=0., opening=.2, blocked_s=1.)
