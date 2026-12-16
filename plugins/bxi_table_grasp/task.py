"""Run a single navigation-to-grasp task against the isolated ELF3 service."""

import asyncio
import base64
from contextlib import suppress
import json
from pathlib import Path
import shlex
import time

import httpx


DECISIONS = ("success", "failed", "uncertain")
CARRY_STAGES = {"carry_return_to_start", "carry_retract_hands", "carry_lower_at_sides", "carry_level_head"}
SCHEMA = {
    "type": "object",
    "properties": {"decision": {"enum": list(DECISIONS)}, "reason": {"type": "string"}},
    "required": ["decision", "reason"],
    "additionalProperties": False,
}


async def after(poll, predicate, timeout, waiting_for):
    deadline = time.monotonic() + timeout
    while True:
        status = await poll()
        if predicate(status):
            return status
        if time.monotonic() >= deadline:
            raise TimeoutError(f"等待{waiting_for}超时")
        await asyncio.sleep(0.15)


def identity(state):
    return state["connection_id"], state["robot"].get("session_id"), state["generation"]


async def capture_cameras(config, connection, session, stop_id, *, pose_only=False):
    timeout = config["camera_timeout_s"]
    command = shlex.join(["bash", "-c", 'source /opt/ros/humble/setup.bash && exec /usr/bin/python3 - "$@"',
                          "table-grasp-snapshot", connection, session, str(stop_id), str(timeout),
                          config["camera_topics"]["head"], config["camera_topics"]["right"],
                          *(["--pose-only"] if pose_only else [])])
    process = await asyncio.create_subprocess_exec(
        "ssh", "-T", "-o", "BatchMode=yes", "-o", "StrictHostKeyChecking=yes", "-o", "ConnectTimeout=5",
        "--", config["ssh_host"], command, stdin=asyncio.subprocess.PIPE,
        stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.PIPE)
    try:
        source = Path(__file__).with_name("capture.py").read_bytes()
        stdout, stderr = await asyncio.wait_for(process.communicate(source), timeout=timeout + 10)
    finally:
        if process.returncode is None:
            with suppress(ProcessLookupError):
                process.kill()
            await process.wait()
    if process.returncode:
        detail = stderr.decode(errors="replace").strip().splitlines()
        raise RuntimeError(f"机器人取帧失败：{detail[-1] if detail else process.returncode}")
    return json.loads(stdout)


async def judge(client, config, evidence):
    prompt = (
        "两张图是同一次抓取结束后的相机图像，顺序为头部、右腕。"
        f"要抓取的目标物：{config['target']}。"
        "仅在看到目标物确实被夹在两根夹指之间并且已脱离桌面时返回 success。"
        "确认空夹、夹错物体、物体仍在桌面或已掉落时返回 failed。"
        "被挡住、看不清目标或无法确认离桌时返回 uncertain。"
        "只输出 JSON，包含 decision 和简短中文 reason。"
    )
    payload = {"model": config["qwen_model"], "messages": [{"role": "user", "content": prompt,
               "images": [evidence[name]["jpeg"] for name in ("head", "right")]}],
               "format": SCHEMA, "stream": False, "think": False, "options": {"temperature": 0}}
    if "qwen_keep_alive" in config:
        payload["keep_alive"] = config["qwen_keep_alive"]
    response = await client.post(config["ollama_url"].rstrip("/") + "/api/chat", timeout=config["qwen_timeout_s"], json=payload)
    result = json.loads(response.raise_for_status().json()["message"]["content"])
    if (not isinstance(result, dict) or result.keys() != {"decision", "reason"}
            or result["decision"] not in DECISIONS or not isinstance(result["reason"], str)):
        raise ValueError("千问返回格式错误")
    return result


class GraspTask:
    def __init__(self, client, navigation, config, key, result, directory, *,
                 capture=capture_cameras, verifier=judge, capture_prompt=None):
        self.client = client
        self.navigation = navigation
        self.config = config
        self.headers = {"X-Shared-Key": key}
        endpoint = config.get("inference_url") or f"http://127.0.0.1:{config['ports']['api']}"
        self.api = endpoint.rstrip("/") + "/api/v1/"
        self.result = result
        self.directory = directory
        self.capture = capture
        self.capture_prompt = capture_prompt
        self.verifier = verifier
        self.robot_status = {}
        self.model_id = config["model_id"]
        self.skip_grasp = config.get("skip_grasp", False)

    async def status(self):
        response = await self.client.get(self.api + "status", headers=self.headers)
        state = response.raise_for_status().json()
        if state.get("table_grasp_plugin") is not True:
            raise RuntimeError("当前端口没有运行桌面抓取插件服务")
        self.robot_status = {"connection": state["connection"], "phase": state["robot"].get("phase"),
                             "running": state["running"], "model_ready": state["model_ready"]}
        return state

    async def command(self, action, *, record_as=None, **payload):
        response = await self.client.post(self.api + action, headers=self.headers, json=payload)
        if response.is_error:
            raise RuntimeError(f"{action} 请求被拒绝：{response.json().get('detail', response.status_code)}")
        request_id = response.json()["request_id"]
        self.result["requests"][record_as or action] = request_id

        def finished(state):
            for operation in state["recent_commands"]:
                if operation["request_id"] != request_id or operation["command"] != action:
                    continue
                if operation["status"] == "succeeded":
                    return True
                if operation["status"] != "pending":
                    raise RuntimeError(f"{action} {operation['status']}：{operation.get('reason', '')}")
                return False
            return False

        return await after(self.status, finished, self.config["operations_timeout_s"], f"{action} 回执")

    async def prepare_model(self):
        if self.config.get("follow_data_platform_model", False):
            response = await self.client.get(self.api + "grasp-model", headers=self.headers)
            if response.is_error:
                raise RuntimeError(response.json().get("detail") or "无法读取数据平台的模型选择")
            selected = response.json()
            self.model_id = selected["model_id"]
            self.result["model_source"] = selected["model_source"]
        self.result["model_id"] = self.model_id
        state = await self.check_standby()
        if state["loaded_model_id"] and state["loaded_model_id"] != self.model_id:
            state = await self.command("unload")
        if state["loaded_model_id"] != self.model_id:
            state = await self.command("load", model_id=self.model_id)
        if not state["model_ready"] or state["loaded_model_id"] != self.model_id:
            raise RuntimeError("指定抓取模型未就绪")

    async def check_standby(self):
        state = await self.status()
        if state["shadow"] or state["connection"] != "disconnected" or state["running"]:
            raise RuntimeError("桌面抓取插件服务需处于未连接的真机待机状态")
        return state

    async def wait_for_bootstrap(self):
        url = f"http://{self.config['robot_ip']}:{self.config['bootstrap_port']}/info"

        async def info():
            try:
                response = await self.client.get(url, headers=self.headers)
                return response.raise_for_status().json()
            except httpx.RequestError:
                return {}

        def ready(state):
            if state.get("occupied") is True or state.get("phase") == "fault":
                raise RuntimeError(f"机器人部署状态无法接入：{state.get('phase')}，occupied={state.get('occupied')}")
            if (state.get("active") is True and self.config.get("delivery")
                    and state.get("table_grasp_carry") is not True):
                raise RuntimeError("当前机器人部署接口未提供搬运模式")
            if (state.get("active") is True and self.config.get("delivery")
                    and state.get("table_grasp_carry_sequence") is not True):
                raise RuntimeError("当前搬运 Mod 缺少回初始姿态、下放和平视的顺序动作")
            return state.get("active") is True and state.get("phase") == "ready"

        info_state = await after(info, ready, self.config["bxi"]["deployment_timeout_s"], "机器人部署复位")
        self.state_names = info_state["profile_spec"]["state_names"]

    async def warm_prompt(self):
        # Loading Qwen can overlap navigation. Only the actual choice is required.
        with suppress(httpx.HTTPError):
            await self.client.post(self.api + "grasp-prompt/warmup", headers=self.headers,
                                   timeout=self.config["qwen_timeout_s"])

    async def select_prompt(self):
        self.result["stage"] = "prompt"
        start = time.monotonic()
        images = await self.capture_prompt(self.config)
        capture_ms = round((time.monotonic() - start) * 1000)
        response = await self.client.post(
            self.api + "grasp-prompt", headers=self.headers, timeout=self.config["qwen_timeout_s"] + 5,
            json={"model_id": self.model_id, "target": self.config["target"], **images})
        if response.is_error:
            raise RuntimeError(response.json().get("detail") or "千问选择提示词失败")
        decision = response.json()
        self.result["policy_task"] = decision.pop("task")
        self.result["prompt"] = {**decision, "capture_ms": capture_ms,
                                 "total_ms": round((time.monotonic() - start) * 1000)}

    async def connect_at_table(self):
        self.result["stage"] = "navigation"
        await self.navigation.wait_for_table()
        self.result["stage"] = "handoff"
        async with self.navigation.handoff():
            await self.wait_for_bootstrap()
            self.result["stage"] = "connect"
            payload = {"robot_ip": self.config["robot_ip"], "bootstrap_port": self.config["bootstrap_port"]}
            if self.config.get("head_capture_size") is not None:
                payload["head_capture_size"] = self.config["head_capture_size"]
            connected = await self.command("connect", **payload)
            connection, session, _ = identity(connected)
            self.result.update(connection_id=connection, start_session_id=session)
            if connected["robot"].get("phase") != "ready" or not session:
                raise RuntimeError("连接后的机器人状态未就绪")
        return connected

    async def execute(self):
        destination = self.config.get("delivery")
        if destination:
            self.result["stage"] = "delivery_endpoint"
            await self.navigation.require_localized(destination["map_id"])
            self.result["delivery"] = {**destination, "status": "pending"}
        if self.skip_grasp:
            self.result.update(stage="standby", decision="skipped")
            await self.check_standby()
            connected = await self.connect_at_table()
            # Carry requires a new holding session even when no policy was started.
            self.result["stage"] = "hold_pose"
            hold_identity = self.confirm_hold(identity(connected), await self.command("stop"))
        else:
            self.result["stage"] = "preload"
            await self.prepare_model()
            warmup = asyncio.create_task(self.warm_prompt())
            try:
                connected = await self.connect_at_table()
                await self.select_prompt()
            finally:
                warmup.cancel()
                await asyncio.gather(warmup, return_exceptions=True)
            hold_identity = await self.grasp_until_verified(connected)
        if hold_identity is None:
            if destination:
                self.result["delivery"]["status"] = "skipped"
            return
        if destination:
            await self.deliver(destination, hold_identity)
        self.result["stage"] = "complete"

    def confirm_hold(self, owned, held):
        hold_identity = identity(held)
        if (hold_identity[0] != owned[0] or hold_identity[2] != owned[2] + 1
                or held["robot"].get("phase") != "holding" or not hold_identity[1]):
            raise RuntimeError("STOP 后未确认本轮保持会话")
        self.result["hold_session_id"] = hold_identity[1]
        return hold_identity

    async def grasp_until_verified(self, current):
        attempt = 0
        while True:
            attempt += 1
            self.result.pop("completion_trigger", None)
            self.result.update(stage="inference", attempt=attempt)
            owned = identity(current)
            held = await self.grasp_once(owned, current["accepted_action_count"])
            hold_identity = self.confirm_hold(owned, held)
            current = await self.verify(hold_identity)
            if current is None:
                return None
            if self.result["decision"] == "success":
                return hold_identity

    async def record_grasp_pose(self, owned):
        self.result["stage"] = "record_grasp_pose"
        pose = await self.capture(self.config, owned[0], owned[1], self.result["requests"]["stop"], pose_only=True)
        # Use the field order advertised by the deployment that accepted this task.
        values = pose.pop("state")
        pose["joints_rad"] = dict(zip(self.state_names[:-2], values[:-2], strict=True))
        pose["gripper_open_fraction"] = dict(zip(self.state_names[-2:], values[-2:], strict=True))
        path = self.directory / "grasp_pose.json"
        temporary = path.with_suffix(".tmp")
        temporary.write_text(json.dumps(pose, ensure_ascii=False, indent=2) + "\n")
        temporary.replace(path)
        self.result["grasp_pose"] = path.name
        return pose

    async def grasp_once(self, owned, actions_before):
        try:
            running = await self.command("start", model_id=self.model_id, task=self.result["policy_task"])
            await self.wait_for_attempt(running, owned, actions_before)
            self.result["stage"] = "hold"
            return await self.command("stop")
        except BaseException:
            # Reconcile a potentially delivered START on this exact connection and generation.
            try:
                current = await self.status()
                if identity(current) == owned and (current["running"] or any(
                        op["command"] == "start" and op["status"] == "pending" for op in current["recent_commands"])):
                    await self.command("stop")
            except Exception as exc:
                self.result["stop_recovery_error"] = str(exc)
            raise

    async def deliver(self, destination, owned):
        delivery = self.result["delivery"]
        delivery["status"] = "preparing"

        def prepared(state):
            robot = state["robot"]
            if identity(state) != owned or robot.get("phase") != "holding":
                raise RuntimeError("搬运准备期间保持会话已变更")
            if robot.get("reason") in CARRY_STAGES:
                self.result["stage"] = robot["reason"]
            return robot.get("carry_lower_done") is True

        def report_steps(count, traveled):
            delivery.update(retreated_steps=count, retreated_m=traveled)

        def record_retry():
            delivery["retried"] = True

        try:
            if not self.skip_grasp:
                await self.record_grasp_pose(owned)
            self.result["stage"] = "carry_preparation"
            await self.command("carry", record_as="carry_lower", session_id=owned[1], lower_arms=True)
            await after(self.status, prepared, self.config["operations_timeout_s"], "手臂下放和头部平视到位")
            self.result["stage"] = "return_to_normal"
            await self.navigation.return_to_normal(owned[1])
            self.robot_status = {}
            if preparation := self.config.get("carry_preparation"):
                steps = preparation["retreat_steps"]
                delivery.update(retreat_steps=steps, retreated_steps=0)
                self.result["stage"] = "carry_retreat"
                async with self.navigation.retreat_action(destination["map_id"]) as retreat:
                    delivery["retreated_m"] = await retreat(steps, report_steps)
            self.result["stage"] = "delivery_navigation"
            delivery["status"] = "navigating"
            await self.navigation.run_delivery(destination, on_retry=record_retry)
            delivery["status"] = "arrived"
            self.result["stage"] = "open_grippers"
            await self.navigation.gripper.open(owned[1], self.config["operations_timeout_s"])
            delivery["status"] = "opened"
        except BaseException:
            delivery["status"] = "interrupted"
            # Only the preparation phase still belongs to the deployment session.
            if self.result["stage"] in CARRY_STAGES | {"carry_preparation", "return_to_normal"}:
                try:
                    current = await self.status()
                    if identity(current) == owned and current["robot"].get("phase") == "holding":
                        await self.command("stop", record_as="delivery_stop")
                except Exception as exc:
                    self.result["stop_recovery_error"] = str(exc)
            raise

    async def wait_for_attempt(self, state, owned, actions_before):
        deadline = time.monotonic() + self.config["attempt_timeout_s"]
        while True:
            if identity(state) != owned or not state["running"]:
                raise RuntimeError(f"本轮推理已中断：{state.get('last_error') or '会话改变'}")
            signal = state.get("stable_grasp") or {}
            if (signal.get("session_id") == owned[1] and signal.get("task_completed") is True
                    and state["accepted_action_count"] > actions_before):
                self.result["completion_trigger"] = "stable_grasp_signal"
                return
            if time.monotonic() >= deadline:
                if state["accepted_action_count"] <= actions_before:
                    raise RuntimeError("执行窗口结束，机器人未接受抓取动作")
                self.result["completion_trigger"] = "attempt_elapsed"
                return
            await asyncio.sleep(0.15)
            state = await self.status()

    async def verify(self, owned):
        try:
            self.result["stage"] = "capture"
            evidence = await self.capture(self.config, owned[0], owned[1], self.result["requests"]["stop"])
            files = {}
            for name in ("head", "right"):
                frame = evidence[name]
                path = self.directory / f"{name}.jpg"
                path.write_bytes(base64.b64decode(frame["jpeg"], validate=True))
                files[name] = {"file": path.name, "stamp_ns": frame["stamp_ns"]}
            self.result["evidence"] = files
            self.result["stage"] = "qwen"
            verdict = await self.verifier(self.client, self.config, evidence)
            if verdict["decision"] not in DECISIONS or not isinstance(verdict["reason"], str):
                raise ValueError("千问返回格式错误")
            state = await self.status()
            if identity(state) != owned or state["robot"].get("phase") != "holding":
                raise RuntimeError("验收期间机器人离开本轮保持状态")
            self.result.update(decision=verdict["decision"], reason=verdict["reason"])
            return state
        except (OSError, asyncio.TimeoutError, ValueError, KeyError, TypeError, RuntimeError, httpx.HTTPError) as exc:
            self.result.update(decision="uncertain", reason=str(exc))
            return None
