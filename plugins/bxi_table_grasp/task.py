"""Run a single navigation-to-grasp task against the isolated ELF3 service."""

import asyncio
import base64
from contextlib import aclosing, suppress
import time

import httpx


REQUIRED_POSITIVES = 3
CARRY_STAGES = {"carry_return_to_start", "carry_retract_hands", "carry_lower_at_sides", "carry_level_head"}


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


def grasp_wrist(task):
    # Existing single-arm models use the right gripper and omit the hand in their tasks.
    task = task.lower()
    return "left" if any(word in task for word in ("left gripper", "left hand", "左手", "左夹爪", "左臂")) else "right"


class GraspTask:
    def __init__(self, client, navigation, config, key, result, directory, *,
                 capture=None, capture_prompt=None):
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

        await after(info, ready, self.config["bxi"]["deployment_timeout_s"], "机器人部署复位")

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
            # A canceled CONNECT may still take effect. Resolve its owner before cleanup.
            connecting = asyncio.create_task(self.command("connect", **payload))
            try:
                connected = await asyncio.shield(connecting)
            except asyncio.CancelledError:
                self.result["connection_id"] = (await connecting)["connection_id"]
                raise
            connection, session, _ = identity(connected)
            self.result.update(connection_id=connection, start_session_id=session)
            if connected["robot"].get("phase") != "ready" or not session:
                raise RuntimeError("连接后的机器人状态未就绪")
        return connected

    async def execute(self):
        try:
            await self.run()
        finally:
            connection = self.result.get("connection_id")
            if connection:
                stage = self.result["stage"]
                self.result["stage"] = "stop_gripper_control"
                try:
                    await self.navigation.gripper.stop_control(connection, self.config["operations_timeout_s"])
                    self.result["gripper_stopped"] = True
                except Exception as exc:
                    self.result["gripper_stop_error"] = str(exc)
                finally:
                    self.result["stage"] = stage
        if "gripper_stop_error" in self.result:
            raise RuntimeError(self.result["gripper_stop_error"])
        self.result["stage"] = "complete"

    async def run(self):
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
            try:
                hold_identity = await self.grasp_until_verified(connected)
            except Exception:
                if destination:
                    self.result["delivery"]["status"] = "skipped"
                raise
        if destination:
            await self.deliver(destination, hold_identity)

    def confirm_hold(self, owned, held):
        hold_identity = identity(held)
        if (hold_identity[0] != owned[0] or hold_identity[2] != owned[2] + 1
                or held["robot"].get("phase") != "holding" or not hold_identity[1]):
            raise RuntimeError("STOP 后未确认本轮保持会话")
        self.result["hold_session_id"] = hold_identity[1]
        return hold_identity

    async def grasp_until_verified(self, current):
        side = grasp_wrist(self.result["policy_task"])
        self.result["wrist"] = side
        attempt = 0
        while True:
            attempt += 1
            self.result.update(stage="inference", attempt=attempt, occupied_count=0)
            owned = identity(current)
            current, frame = await self.grasp_once(owned, current["accepted_action_count"])
            hold_identity = self.confirm_hold(owned, current)
            if frame is not None:
                path = self.directory / f"{side}.jpg"
                path.write_bytes(base64.b64decode(frame["jpeg"], validate=True))
                self.result.update(decision="success", completion_trigger="wrist_occupied",
                                   evidence={side: {"file": path.name, "stamp_ns": frame["stamp_ns"]}})
                return hold_identity

    async def grasp_once(self, owned, actions_before):
        try:
            running = await self.command("start", model_id=self.model_id, task=self.result["policy_task"])
            frame = await self.wait_for_attempt(running, owned, actions_before)
            self.result["stage"] = "hold"
            return await self.command("stop"), frame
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
        except BaseException:
            delivery["status"] = "interrupted"
            raise

    async def wait_for_attempt(self, state, owned, actions_before):
        deadline = time.monotonic() + self.config["attempt_timeout_s"]
        checking = None
        try:
            while True:
                if identity(state) != owned or not state["running"]:
                    raise RuntimeError(f"本轮推理已中断：{state.get('last_error') or '会话改变'}")
                if checking is not None and checking.done():
                    return checking.result()
                if time.monotonic() >= deadline:
                    if state["accepted_action_count"] <= actions_before:
                        raise RuntimeError("执行窗口结束，机器人未接受抓取动作")
                    return None
                if checking is None and state["accepted_action_count"] > actions_before:
                    checking = asyncio.create_task(self.verify_wrist())
                if checking is None:
                    await asyncio.sleep(0.15)
                else:
                    await asyncio.wait((checking,), timeout=0.15)
                state = await self.status()
        finally:
            if checking is not None and not checking.done():
                checking.cancel()
                await asyncio.gather(checking, return_exceptions=True)

    async def verify_wrist(self):
        async with aclosing(self.capture(self.config, self.result["wrist"])) as frames:
            async for frame in frames:
                response = await self.client.post(
                    self.api + "grasp-wrist", headers=self.headers, json={"image": frame["jpeg"]},
                    timeout=self.config["qwen_timeout_s"] + 5)
                occupied = response.raise_for_status().json()["occupied"]
                count = self.result["occupied_count"] + 1 if occupied is True else 0
                self.result["occupied_count"] = count
                if count == REQUIRED_POSITIVES:
                    return frame
        raise RuntimeError("腕部相机画面中断")
