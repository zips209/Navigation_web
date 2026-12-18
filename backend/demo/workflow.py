"""Run a navigation-to-grasp task using the inference server's resident model."""

import asyncio
import socket
import time

import httpx


CARRY_STAGES = {"carry_return_to_start", "carry_retract_hands", "carry_lower_at_sides", "carry_level_head", "carry_lower_and_level"}


def inference_api(config):
    return config["inference_url"].rstrip("/") + "/api/v1/"


def model_status(state):
    if state.get("model_loading") or (state.get("model_busy") and not state.get("model_ready")):
        return dict(state="loading", message="服务器正在加载模型")
    model_id = state.get("loaded_model_id")
    if not state.get("model_ready") or not model_id:
        return dict(state="unloaded", message="请于服务器端加载模型")
    name = state.get("loaded_model_name") or state.get("model_name") or model_id
    return dict(state="ready", model_id=model_id, model_name=name, message="")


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


class EndDemo(Exception):
    """Operator requested an orderly exit from deployment."""


class GraspTask:
    def __init__(self, client, navigation, config, key, result, directory, *,
                 capture_prompt=None, cancel_requested=lambda: False):
        self.preempted = False
        self.cancel_requested = cancel_requested
        self.client = client
        self.navigation = navigation
        self.config = config
        self.headers = {"X-Shared-Key": key}
        self.api = inference_api(config)
        self.result = result
        self.directory = directory
        self.capture_prompt = capture_prompt
        self.robot_status = {}
        self.model_id = result.get("model_id")
        self.skip_grasp = config.get("skip_grasp", False)

    async def status(self):
        try:
            response = await self.client.get(self.api + "status", headers=self.headers)
            state = response.raise_for_status().json()
        except (httpx.HTTPError, ValueError) as exc:
            raise RuntimeError("无法连接推理服务器") from exc
        self.robot_status = {"connection": state["connection"], "phase": (state["robot"] or {}).get("phase"),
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

    def check_model(self, state):
        model = model_status(state)
        if model["state"] != "ready":
            raise RuntimeError(model["message"])
        if self.model_id is not None and self.model_id != model["model_id"]:
            raise RuntimeError("服务器模型已切换，请重新开始演示")
        self.model_id = model["model_id"]
        self.result.update(model_id=self.model_id, model_source="server")

    async def check_standby(self):
        state = await self.status()
        if not self.skip_grasp:
            self.check_model(state)
        if state["shadow"] or state["connection"] != "disconnected" or state["running"]:
            raise RuntimeError("推理服务器需处于未连接的真机待机状态")
        return state

    async def wait_for_bootstrap(self, robot_ip):
        url = f"http://{robot_ip}:{self.config['bootstrap_port']}/info"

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

    def check_end_demo(self):
        if self.cancel_requested():
            raise EndDemo

    async def select_until_canceled(self):
        selecting = asyncio.create_task(self.select_prompt())
        try:
            while not selecting.done():
                self.check_end_demo()
                await asyncio.wait((selecting,), timeout=.15)
            await selecting
        finally:
            if not selecting.done():
                selecting.cancel()
                await asyncio.gather(selecting, return_exceptions=True)

    async def connect_at_table(self):
        self.result["stage"] = "navigation"
        arrival = await self.navigation.navigate_to_table()
        self.result["stage"] = "table_approach"
        await self.navigation.approach_table(arrival)
        await self.check_standby()
        robot_ip = await asyncio.to_thread(socket.gethostbyname, self.config["robot_ip"])
        if self.cancel_requested():
            raise asyncio.CancelledError
        self.result["stage"] = "handoff"
        async with self.navigation.handoff():
            await self.wait_for_bootstrap(robot_ip)
            self.result["stage"] = "connect"
            payload = {"robot_ip": robot_ip, "bootstrap_port": self.config["bootstrap_port"]}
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
        self.result["stage"] = "standby"
        await self.check_standby()
        try:
            connected = await self.connect_at_table()
            self.check_end_demo()
            if self.skip_grasp:
                self.result["decision"] = "skipped"
                self.result["stage"] = "hold_pose"
                hold_identity = self.confirm_hold(identity(connected), await self.command("stop"))
            else:
                self.check_model(connected)
                await self.select_until_canceled()
                hold_identity = await self.grasp_until_verified(connected)
            self.check_end_demo()
        except (Exception, asyncio.CancelledError) as exc:
            if destination:
                self.result["delivery"]["status"] = "skipped"
            if self.result.get("connection_id"):
                stage = self.result["stage"]
                if isinstance(exc, EndDemo):
                    self.result["decision"] = "skipped"
                try:
                    await self.exit_grasp()
                except Exception as recovery:
                    reason = "操作员结束演示" if isinstance(exc, EndDemo) else str(exc)
                    raise RuntimeError(f"{stage}：{reason}；恢复 normal 失败：{recovery}") from recovery
                self.result["stage"] = stage
            if isinstance(exc, EndDemo):
                raise asyncio.CancelledError from exc
            raise
        if destination:
            await self.deliver(destination, hold_identity)

    async def exit_grasp(self):
        self.result["stage"] = "cancel_recovery"
        state = await self.status()
        if state.get("connection_id") != self.result["connection_id"]:
            raise RuntimeError("复位时部署连接已变更")
        owned = identity(state)
        pending = any(op["status"] == "pending" and op["command"] in ("start", "stop")
                      for op in state.get("recent_commands", ()))
        if pending or state["running"] or state["robot"].get("phase") != "holding":
            held = await self.command("stop")
            owned = identity(held)
            if owned[0] != self.result["connection_id"] or not owned[1] or held["robot"].get("phase") != "holding":
                raise RuntimeError("退出抓取时未确认保持会话")
            self.result["hold_session_id"] = owned[1]
        if not self.preempted:
            await self.retract_and_return(owned)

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
            self.check_end_demo()
            attempt += 1
            self.result.update(stage="inference", attempt=attempt)
            owned = identity(current)
            current, evidence = await self.grasp_once(owned, current["accepted_action_count"])
            hold_identity = self.confirm_hold(owned, current)
            if evidence is not None:
                self.result.update(decision="success", completion_trigger="gripper_blocked",
                                   evidence={side: evidence})
                return hold_identity

    async def grasp_once(self, owned, actions_before):
        def ready(state):
            self.check_end_demo()
            if identity(state) != owned:
                raise RuntimeError("等待推理期间抓取会话已变更")
            self.check_model(state)
            return not state.get("model_busy")

        await after(self.status, ready, self.config["operations_timeout_s"], "推理工作进程空闲")
        running = await self.command("start", model_id=self.model_id, task=self.result["policy_task"])
        evidence = await self.wait_for_attempt(running, owned, actions_before)
        self.result["stage"] = "hold"
        return await self.command("stop"), evidence

    async def retract_and_return(self, owned):
        def prepared(state):
            robot = state["robot"]
            if identity(state) != owned or robot.get("phase") != "holding":
                raise RuntimeError("搬运准备期间保持会话已变更")
            if robot.get("reason") in CARRY_STAGES:
                self.result["stage"] = robot["reason"]
            return robot.get("carry_lower_done") is True

        self.result["stage"] = "carry_preparation"
        await self.command("carry", record_as="carry_lower", session_id=owned[1], lower_arms=True)
        await after(self.status, prepared, self.config["operations_timeout_s"], "手臂下放和头部平视到位")
        self.result["stage"] = "return_to_normal"
        await self.navigation.return_to_normal(owned[1])
        self.robot_status = {}
        self.result["normal_confirmed"] = True

    async def deliver(self, destination, owned):
        delivery = self.result["delivery"]
        delivery["status"] = "preparing"

        def report_distance(traveled):
            delivery["retreated_m"] = traveled

        def record_retry():
            delivery["retried"] = True

        try:
            await self.retract_and_return(owned)
            if self.cancel_requested():
                raise asyncio.CancelledError
            if self.config.get("carry_preparation"):
                delivery["retreated_m"] = 0.
                self.result["stage"] = "carry_retreat"
                async with self.navigation.retreat_action(destination["map_id"]) as retreat:
                    delivery["retreated_m"] = await retreat(report_distance)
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
                self.check_end_demo()
                if identity(state) != owned or not state["running"]:
                    raise RuntimeError(f"本轮推理已中断：{state.get('last_error') or '会话改变'}")
                if checking is not None and checking.done():
                    return checking.result()
                if time.monotonic() >= deadline:
                    if state["accepted_action_count"] <= actions_before:
                        raise RuntimeError("执行窗口结束，机器人未接受抓取动作")
                    return None
                if checking is None and state["accepted_action_count"] > actions_before:
                    checking = asyncio.create_task(self.navigation.gripper.wait_for_blocked(
                        self.result["wrist"], self.config.get("gripper_blocked_s", 1.0)))
                if checking is None:
                    await asyncio.sleep(0.15)
                else:
                    await asyncio.wait((checking,), timeout=0.15)
                state = await self.status()
        finally:
            if checking is not None and not checking.done():
                checking.cancel()
                await asyncio.gather(checking, return_exceptions=True)
