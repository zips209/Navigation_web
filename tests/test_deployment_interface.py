"""Exercise the bootstrap contract with no ROS node or robot connection."""
import asyncio
from contextlib import asynccontextmanager
import json
import threading
from types import SimpleNamespace
from unittest.mock import AsyncMock, Mock

import httpx
import pytest

from backend.robot.gripper import GripperClient
from backend.demo.workflow import GraspTask
from backend.demo.workbench import WorkbenchGrasp


def test_demo_initialization_only_polls_status_and_recovers(tmp_path, monkeypatch):
    key = tmp_path / "key"
    key.write_text("test")
    path = tmp_path / "config.json"
    path.write_text(json.dumps(dict(inference_url="http://gpu:18088", deployment_key_file=str(key))))
    adapter = SimpleNamespace(ownership=None, stop=threading.Event())
    calls = []

    def reply(request):
        calls.append((request.method, str(request.url)))
        if len(calls) == 1:
            raise httpx.ConnectError("offline")
        assert grasp.model["state"] == "offline"
        adapter.stop.set()
        return httpx.Response(200, json=dict(table_grasp_plugin=True, model_ready=True,
                                            loaded_model_id="demo", loaded_model_name="抓取模型"))

    client = httpx.Client(transport=httpx.MockTransport(reply))
    factory = Mock(return_value=client)
    monkeypatch.setattr(httpx, "Client", factory)
    grasp = WorkbenchGrasp(adapter, path)
    factory.assert_not_called()
    assert grasp.model["state"] == "idle"
    finished = threading.Event()
    monitor = grasp.monitor_model

    def run():
        monitor()
        finished.set()

    grasp.monitor_model = run
    grasp.initialize()
    assert finished.wait(5)
    factory.assert_called_once()
    assert calls == [("GET", "http://gpu:18088/api/v1/status")] * 2
    assert grasp.model["model_name"] == "抓取模型" and not grasp.model["message"]


@pytest.mark.parametrize("response, expected", [
    (None, "无法连接推理服务器"),
    ({"model_ready": False, "model_id": "old"}, "请于服务器端加载模型"),
    ({"model_ready": False, "model_busy": True}, "服务器正在加载模型"),
])
def test_start_rechecks_resident_model_before_any_scan(tmp_path, monkeypatch, response, expected):
    key = tmp_path / "key"
    key.write_text("test")
    path = tmp_path / "config.json"
    path.write_text(json.dumps(dict(inference_url="http://gpu:18088", deployment_key_file=str(key))))
    adapter = SimpleNamespace(ownership=None, command=Mock())
    grasp = WorkbenchGrasp(adapter, path)
    grasp.model = dict(state="ready", model_id="old", model_name="old", message="")

    def reply(request):
        assert request.method == "GET" and str(request.url) == "http://gpu:18088/api/v1/status"
        assert request.headers["X-Shared-Key"] == "test"
        if response is None:
            raise httpx.ConnectError("offline")
        return httpx.Response(200, json=response)

    client = httpx.Client(transport=httpx.MockTransport(reply))
    monkeypatch.setattr(httpx, "Client", lambda **kwargs: client)
    with pytest.raises(ValueError, match=expected):
        grasp.start({"map_id": "m"}, scan=True)
    assert grasp.model["message"] == expected and "model_id" not in grasp.model
    adapter.command.assert_not_called()
    assert grasp.job is None


def test_unified_service_reports_resident_display_name_and_demo_routes(tmp_path):
    key = tmp_path / "key"
    key.write_text("test")
    config = dict(inference_url="http://gpu:18088", deployment_key_file=str(key), delivery=True)
    grasp = WorkbenchGrasp(SimpleNamespace(ownership=None), tmp_path / "config.json")
    paths = {}

    def reply(request):
        assert request.method == "GET" and request.url.port == 18088
        if request.url.path == "/openapi.json":
            return httpx.Response(200, json={"paths": paths})
        assert request.headers["X-Shared-Key"] == "test"
        if request.url.path == "/api/v1/models":
            return httpx.Response(200, json=[dict(model_id="old", display_name="旧模型"),
                                           dict(model_id="resident", display_name="双臂抓取")])
        assert request.url.path == "/api/v1/status"
        return httpx.Response(200, json=dict(model_ready=True, loaded_model_id="resident", model_id="old"))

    with httpx.Client(transport=httpx.MockTransport(reply)) as client:
        model = grasp.refresh_model(client, config)
        assert model["model_name"] == "双臂抓取" and "演示接口" in model["message"]
        for route in ("grasp-prompt", "grasp-wrist", "carry"):
            paths["/api/v1/" + route] = {"post": {}}
        assert grasp.refresh_model(client, config) == dict(
            state="ready", model_id="resident", model_name="双臂抓取", message="")


def test_model_change_during_navigation_prevents_control_handoff(tmp_path):
    async def run():
        nav = SimpleNamespace(navigate_to_table=AsyncMock(), approach_table=AsyncMock(), handoff=Mock())
        models = iter(["a", "b"])
        def reply(request):
            assert request.method == "GET" and request.url.path == "/api/v1/status"
            return httpx.Response(200, json=dict(model_ready=True, loaded_model_id=next(models),
                                                 shadow=False, running=False, connection="disconnected", robot={}))

        async with httpx.AsyncClient(transport=httpx.MockTransport(reply)) as client:
            task = GraspTask(client, nav, {"inference_url": "http://gpu:18088"}, "key", {}, tmp_path)
            with pytest.raises(RuntimeError, match="模型已切换"):
                await task.execute()
        nav.navigate_to_table.assert_awaited_once()
        nav.handoff.assert_not_called()

    asyncio.run(run())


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
                await task.wait_for_bootstrap("127.0.0.1")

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

    class Gripper:
        async def wait_for_blocked(self, side, duration):
            assert side == "right" and state["running"]
            events.append("verify")
            if outcome == "verify_error":
                raise RuntimeError("验收中断")
            return {"blocked_s": duration}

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

        async def navigate_to_table(self):
            return None

        async def approach_table(self, arrival):
            events.append("table")

        @asynccontextmanager
        async def handoff(self):
            events.append("handoff")
            yield

        @asynccontextmanager
        async def retreat_action(self, map_id):
            async def retreat(report):
                assert events[-1] == "normal"
                events.append("retreat")
                report(.3)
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
            task = GraspTask(client, Navigation(), config, "test", result, tmp_path)
            task.select_prompt = AsyncMock()
            if outcome == "arrived":
                await task.execute()
                assert result["stage"] == "complete" and result["decision"] == "success"
            else:
                error = asyncio.CancelledError if outcome == "cancel" else RuntimeError
                with pytest.raises(error):
                    await task.execute()
                assert result["stage"] != "complete"
        expected = ["table", "handoff", "connect", "start"] + ["verify"] + ["stop"]
        if outcome == "verify_error":
            assert events == expected + ["carry", "normal", "stop_control"]
            assert result["normal_confirmed"] and result["stage"] == "inference"
            assert result["gripper_stopped"] and result["delivery"]["status"] == "skipped"
            return
        expected.extend(["carry", "normal"])
        if outcome != "handoff":
            expected.extend(["retreat", "delivery", "retry"])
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

        state = dict(connection_id="demo", generation=0, running=False,
                     robot=dict(session_id="a", phase="ready"))

        async def command(action, **payload):
            if action == "connect":
                started.set()
                await resume.wait()
            elif action == "stop":
                state.update(generation=1, robot=dict(session_id="b", phase="holding"))
            else:
                assert action == "carry"
                state["robot"]["carry_lower_done"] = True
            return state

        task = task_for(tmp_path, {"active": True, "phase": "ready"})
        task.config.update(delivery=None, skip_grasp=True, operations_timeout_s=1)
        task.skip_grasp = True
        task.check_standby = AsyncMock()
        task.navigation = SimpleNamespace(handoff=handoff, navigate_to_table=AsyncMock(), approach_table=AsyncMock(), gripper=AsyncMock())
        task.command = command
        task.status = AsyncMock(return_value=state)
        task.navigation.return_to_normal = AsyncMock()
        async with task.client:
            execution = asyncio.create_task(task.execute())
            await started.wait()
            execution.cancel()
            resume.set()
            with pytest.raises(asyncio.CancelledError):
                await execution
        task.navigation.return_to_normal.assert_awaited_once_with("b")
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


def test_workflow_controls_each_phase_independently(tmp_path, monkeypatch):
    import yaml
    from backend import config

    settings = config.load_workflow()
    settings['navigation_timeout_s'] = 10
    settings['approach']['timeout_s'] = 20
    settings['retreat']['timeout_s'] = 30
    settings['retreat']['enabled'] = False
    workflow = tmp_path / 'workflow.yaml'
    workflow.write_text(yaml.safe_dump(settings))
    monkeypatch.setattr(config, 'WORKFLOW', workflow)
    machine = tmp_path / 'machine.json'
    machine.write_text('{"bxi":{"activate_via":"waypoint","arrival_timeout_s":999}}')
    grasp = WorkbenchGrasp(SimpleNamespace(ownership=None), machine)
    current = grasp.load_config()
    assert current['bxi'] == dict(activate_via='waypoint',
                                  approach_timeout_s=20, retreat_timeout_s=30,
                                  arrival_timeout_s=10, deployment_timeout_s=45)
    assert current['carry_preparation'] is False
