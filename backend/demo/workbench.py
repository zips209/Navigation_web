"""Robot-local integration for the BXI navigation workbench."""

import asyncio
from contextlib import asynccontextmanager, suppress
from dataclasses import dataclass
from functools import partial
import json
import logging
from pathlib import Path
import signal
import subprocess
import threading
import time
from uuid import uuid4

import httpx

from backend.config import load_workflow
from .capture import prompt_images
from backend.robot.gripper import GripperClient
from .navigation import BxiNavigation
from .approach import GATEWAY_COMMAND, approach_table
from .retreat import REVERSE_COMMAND, motion_monitor, reverse_until_clear
from .workflow import GraspTask, inference_api, model_status


NAVIGATION_VELOCITY_TOPICS = (
    REVERSE_COMMAND, "/cmd_vel", GATEWAY_COMMAND, "/motion_commands",
    "/hardware/state_machine_info", "/bxi/control/ownership",
    "/nav/odom", "/scan", "/nav/obstacle_state", "/nav/status",
)


class SingleGoalFailed(RuntimeError):
    pass


class WorkbenchNavigation(BxiNavigation):
    def __init__(self, client, adapter, config, plan_id, gripper, result, cancel=None):
        local = adapter.client
        super().__init__(client, {**config, "user_id": local.user_id, "sn": local.sn}, local.host, local._key)
        self.adapter = adapter
        self.plan_id = plan_id
        self.cancel = cancel
        self.result = result
        self.gripper = gripper
        self.delivery_session = None

    def check_movement(self):
        if self.delivery_session:
            self.gripper.require_holding(self.delivery_session)
        elif not self.gripper.normal():
            raise RuntimeError("桌前导航需要处于正常步态")

    async def return_to_normal(self, session):
        await self.gripper.hold_for_normal(session, self.config["deployment_timeout_s"])
        self.delivery_session = session

    async def navigate_to_table(self):
        adapter = self.adapter
        with adapter.lock:
            epoch = adapter._estop_epoch
            plan = adapter.demo_plan
            if not plan or plan["id"] != self.plan_id:
                raise RuntimeError("桌前目标已更新，请重新生成")
        await self.wait_for_single_goal(
            "桌前对齐", lambda: adapter.command("demo_navigate", {"plan_id": self.plan_id}),
            map_id=plan["map_id"])
        return plan, epoch

    async def approach_table(self, arrival):
        plan, epoch = arrival
        adapter = self.adapter

        def check_control():
            if self.cancel is not None and self.cancel.is_set():
                raise asyncio.CancelledError
            self.check_movement()
            with adapter.lock:
                if (adapter.estop_active or adapter._estop_epoch != epoch or adapter._has_task()
                        or adapter.control_state.get("manual") or adapter.control_state.get("stick_active")
                        or adapter.demo_plan is not plan or adapter.runtime.get("localized") is not True
                        or adapter.runtime.get("active_map_id") != plan["map_id"]):
                    raise RuntimeError("靠桌被急停、其他导航、手柄接管或定位变化中断")

        check_control()
        node = adapter.ownership.node
        self.table_outline = await approach_table(
            node, plan, check_control, self.result, self.config["approach_timeout_s"])
        check_control()
        if self.result.get("approach_warning"):
            adapter.note(self.result["approach_warning"], "warning")

    async def wait_for_single_goal(self, label, submit, *, deadline=None, map_id=None):
        adapter = self.adapter
        with adapter.lock:
            epoch = adapter._estop_epoch
            stamp_before = max(adapter.nav.get("stamp_ms") or 0, time.time_ns() // 1_000_000)
            adapter.nav_updates.clear()
        self.check_movement()
        submitted = asyncio.create_task(asyncio.to_thread(submit))
        try:
            await asyncio.shield(submitted)
            if deadline is None:
                deadline = time.monotonic() + self.config["table_timeout_s"]
            accepted = False
            while time.monotonic() < deadline:
                self.check_movement()
                with adapter.lock:
                    if (adapter.estop_active or adapter._estop_epoch != epoch
                            or adapter.control_state.get("manual")
                            or adapter.runtime.get("localized") is not True
                            or (map_id is not None and adapter.runtime.get("active_map_id") != map_id)):
                        raise RuntimeError(f"{label}已被急停、手柄接管或定位中断")
                    updates = tuple(adapter.nav_updates)
                    adapter.nav_updates.clear()
                for nav in updates:
                    if (nav.get("stamp_ms") or 0) <= stamp_before:
                        continue
                    state = nav.get("state")
                    # The gateway may cancel the previous goal before starting this one.
                    if state in ("starting", "pursuing", "navigating", "blocked"):
                        accepted = True
                    elif accepted and state == "succeeded":
                        return
                    elif accepted and state == "failed":
                        raise SingleGoalFailed(f"{label}未完成：{nav.get('error_code') or state}")
                    elif accepted and state == "canceled":
                        raise RuntimeError(f"{label}未完成：{nav.get('error_code') or state}")
                await asyncio.sleep(.15)
            raise TimeoutError(f"等待{label}到达超时" if accepted else f"BXI 尚未确认新的{label}目标")
        except SingleGoalFailed:
            # The navigation gateway has already terminated this goal.
            raise
        except BaseException:
            try:
                await submitted
                await asyncio.to_thread(adapter._post_navigation, "/api/v1/nav/cancel", {})
            except Exception as exc:
                adapter.note(f"结束{label}请求异常：{exc}", "warning")
            raise

    def start_delivery_goal(self, target):
        adapter = self.adapter
        with adapter.commands:
            with adapter.lock:
                if (adapter.estop_active or adapter._has_task()
                        or adapter.control_state.get("manual") or adapter.control_state.get("stick_active")):
                    raise RuntimeError("有其他导航任务、急停或手柄接管，无法下发搬运目标")
            return adapter.start_navigation("navigate", {"map_id": target["map_id"], "goals": [target["goal"]]})

    async def run_delivery(self, target, *, on_retry=None):
        map_id = target["map_id"]
        await self.wait_for_delivery_localization(map_id)
        deadline = time.monotonic() + self.config["arrival_timeout_s"]

        def submit():
            return self.start_delivery_goal(target)

        try:
            await self.wait_for_single_goal("搬运单点导航", submit, deadline=deadline, map_id=map_id)
        except SingleGoalFailed:
            if time.monotonic() >= deadline:
                raise
            if on_retry is not None:
                on_retry()
            await self.wait_for_single_goal("搬运单点导航", submit, deadline=deadline, map_id=map_id)

    @asynccontextmanager
    async def retreat_action(self, map_id):
        adapter = self.adapter
        if adapter.ownership is None:
            raise RuntimeError("主控 ROS 连接不可用，无法后退")
        await self.wait_for_delivery_localization(map_id)
        with adapter.lock:
            epoch = adapter._estop_epoch

        def check_control():
            self.check_movement()
            with adapter.lock:
                if (adapter.estop_active or adapter._estop_epoch != epoch
                        or adapter.control_state.get("manual") or adapter.control_state.get("stick_active")
                        or adapter._has_task()
                        or adapter.runtime.get("active_map_id") != map_id
                        or adapter.runtime.get("localized") is not True):
                    raise RuntimeError("后退被急停、其他导航、手柄接管或定位中断")

        async def move(report):
            check_control()
            node = adapter.ownership.node
            async with motion_monitor(node, check_control) as check_monitor:
                return await reverse_until_clear(node, check_monitor, self.table_outline, adapter.obstacles,
                                                 self.config["retreat_timeout_s"], report)

        yield move

    async def http_request(self, method, path, payload=None):
        return await asyncio.to_thread(self.adapter.api, method, path, payload)


@dataclass
class Job:
    identifier: str
    target: str
    cancel: threading.Event
    model_id: str | None


class WorkbenchGrasp:
    def __init__(self, adapter, config_path):
        self.adapter = adapter
        self.config_path = config_path
        self.lock = threading.Lock()
        self.job = None
        self.progress = {"stage": "idle"}
        self.model = dict(state="idle", message="请先进行演示初始化")
        self.model_poll = None
        self.deployment = None
        if adapter.ownership:
            from rclpy.qos import QoSProfile
            from std_msgs.msg import String

            self.gripper = GripperClient(adapter)
            self.deployment_subscription = adapter.ownership.node.create_subscription(
                String, "/model_deployment/control", self.receive_deployment, QoSProfile(depth=1))

    def receive_deployment(self, message):
        try:
            status = json.loads(message.data)
        except ValueError:
            return
        if not isinstance(status, dict):
            return
        phase = status.get("phase")
        with self.lock:
            self.deployment = (time.monotonic(), {
                "connection": "connected" if status.get("connected") else "disconnected",
                "phase": phase, "running": phase == "running",
            }) if status.get("active") else None

    def load_config(self):
        config = json.loads(self.config_path.read_text())
        workflow = load_workflow()
        config.update(workflow["grasp"])
        config["bxi"] = {
            **config.get("bxi", {}),
            "deployment_timeout_s": workflow["grasp"]["deployment_timeout_s"],
            "arrival_timeout_s": workflow["navigation_to_endpoint"]["timeout_s"],
            "table_timeout_s": workflow["navigation_to_table"]["timeout_s"],
            "approach_timeout_s": workflow["approach"]["timeout_s"],
            "retreat_timeout_s": workflow["retreat"]["timeout_s"],
        }
        config["delivery"] = workflow["navigation_to_endpoint"]["enabled"]
        config["carry_preparation"] = workflow["retreat"]["enabled"]
        return config

    def configuration_error(self):
        if not self.config_path.is_file():
            return "网页抓取配置尚未部署"
        return ""

    def describe_model(self, client, config, headers, state, model):
        with self.lock:
            previous = self.model
        same_model = previous.get("model_id") == model["model_id"]
        if model["model_name"] == model["model_id"]:
            if same_model:
                model["model_name"] = previous["model_name"]
            else:
                # The catalogue only supplies a label. The status ID is authoritative.
                with suppress(httpx.HTTPError, ValueError):
                    models = client.get(inference_api(config) + "models", headers=headers).raise_for_status()
                    for item in models.json():
                        if item["model_id"] == model["model_id"] and item.get("display_name"):
                            model["model_name"] = item["display_name"]
                            break

        # Older 8088 builds can report a resident model without the Demo routes.
        if state.get("table_grasp_plugin") or (same_model and not previous["message"]):
            return
        schema = client.get(config["inference_url"].rstrip("/") + "/openapi.json")
        if schema.is_success:
            paths = schema.json()["paths"]
            required = ["grasp-prompt"]
            if config.get("delivery"):
                required.append("carry")
            if any("/api/v1/" + route not in paths for route in required):
                model["message"] = "推理服务器尚未提供完整的演示接口"

    def refresh_model(self, client, config):
        headers = {"X-Shared-Key": Path(config["deployment_key_file"]).read_text().strip()}
        try:
            response = client.get(inference_api(config) + "status", headers=headers)
            state = response.raise_for_status().json()
            model = model_status(state)
            if model["state"] == "ready":
                self.describe_model(client, config, headers, state, model)
        except (httpx.HTTPError, ValueError):
            model = dict(state="offline", message="无法连接推理服务器")
        with self.lock:
            self.model = model
        return model

    def initialize(self):
        with self.lock:
            self.model = dict(state="checking", message="正在连接推理服务器")
            if self.model_poll is None:
                self.model_poll = threading.Event()
                threading.Thread(target=self.monitor_model, daemon=True).start()
            self.model_poll.set()

    def monitor_model(self):
        with httpx.Client(timeout=3, trust_env=False) as client:
            while not self.adapter.stop.is_set():
                self.model_poll.wait(2)
                self.model_poll.clear()
                if self.adapter.stop.is_set():
                    break
                try:
                    config = self.load_config()
                    self.refresh_model(client, config)
                except (OSError, ValueError, KeyError):
                    with self.lock:
                        self.model = dict(state="offline", message="无法读取推理服务器配置")

    def snapshot(self):
        with self.lock:
            result = {**self.progress, "active": self.job is not None, "model": self.model,
                      "unavailable": self.configuration_error() or self.model["message"]}
            deployment = self.deployment
        with self.adapter.lock:
            adapter = self.adapter
            gait = adapter.gait if time.monotonic() - adapter.gait_received < 2.0 else None
            result.update(gait=gait, nav=adapter.nav.get("state") if adapter.ws_connected else None,
                          tour=adapter.tour.get("state") if adapter.bridge else None,
                          estop=adapter.estop_active, manual=bool(adapter.control_state.get("manual")))
        if gait and gait["name"] == "com.bxi.model_deployment/deployment":
            if deployment and time.monotonic() - deployment[0] < 2:
                result["robot"] = dict(deployment[1])
            elif not result["active"]:
                result["robot"] = {}
        else:
            result["robot"] = {}
        return result

    def command(self, body):
        action = body['action']
        if action == 'start_demo':
            return self.start(body, scan=True)
        if action == 'start':
            return self.start(body)
        if action == 'cancel':
            return self.cancel()
        raise ValueError('未知抓取操作')

    def start(self, body, *, skip_grasp=False, scan=False):
        plan_id = None if scan else body.get("plan_id")
        blocker = self.configuration_error()
        if blocker:
            raise ValueError(blocker)
        config = self.load_config()
        config["skip_grasp"] = skip_grasp
        model_id = None
        if not skip_grasp:
            with httpx.Client(timeout=3, trust_env=False) as client:
                model = self.refresh_model(client, config)
            if model["message"]:
                raise ValueError(model["message"])
            model_id = model["model_id"]
        target = body.get("target", config.get("target") or "桌面物体")
        if not isinstance(target, str) or not target.strip():
            raise ValueError("目标物品描述不能为空")
        with self.adapter.lock:
            if scan:
                map_id = body.get("map_id")
                runtime = self.adapter.runtime
                if not map_id or map_id != runtime.get("active_map_id") or not runtime.get("localized"):
                    raise ValueError("请先加载所选地图并完成定位")
                config["scan_map_id"] = map_id
            else:
                plan = self.adapter.demo_plan
                if not plan or not plan_id or plan["id"] != plan_id:
                    raise ValueError("请先扫描并预览当前桌前目标")
                map_id = plan["map_id"]
            if config.get("delivery"):
                goal = self.adapter.demo_endpoint(map_id)
                if goal is None:
                    raise ValueError("请在 Demo 的「演示终点」中为当前地图保存终点")
                config["delivery"] = {"map_id": map_id, "goal": goal}
            if self.adapter.estop_active or self.adapter._has_task() or self.adapter.control_state.get("stick_active"):
                raise ValueError("请先结束当前任务或解除接管")
        with self.lock:
            if self.job is not None:
                raise ValueError("已有抓取任务正在执行")
            job = Job(uuid4().hex, target.strip(), threading.Event(), model_id)
            self.job = job
            self.progress = {"stage": "starting", "task_id": job.identifier, "target": job.target}
        threading.Thread(target=self.run, args=(job, config, plan_id), daemon=True).start()
        return self.snapshot()

    def cancel(self):
        with self.lock:
            if self.job:
                self.job.cancel.set()
                if self.progress["stage"] == "scanning":
                    self.adapter.scan_cancel.set()
        return self.snapshot()

    def run(self, job, config, plan_id):
        result = {"stage": "starting", "task_id": job.identifier, "target": job.target, "requests": {}}
        if job.model_id:
            result.update(model_id=job.model_id, model_source="server")
        directory = self.adapter.data_root / "table-grasp" / job.identifier
        recording = None
        try:
            directory.mkdir(parents=True)
            if plan_id is None:
                result["stage"] = "scanning"
                self.publish(result)
                if job.cancel.is_set():
                    raise asyncio.CancelledError
                plan = self.adapter.command("demo_plan", {})["demo_plan"]
                if job.cancel.is_set():
                    raise asyncio.CancelledError
                if not plan or plan["map_id"] != config["scan_map_id"]:
                    raise ValueError("定位地图已变化，请重新开始演示")
                plan_id = plan["id"]
            try:
                recording = subprocess.Popen(
                    ["ros2", "bag", "record", "-o", str(directory / "navigation-velocity"),
                     *NAVIGATION_VELOCITY_TOPICS],
                    stdin=subprocess.DEVNULL, start_new_session=True)
            except OSError:
                logging.exception("无法为抓取任务 %s 启动导航速度记录", job.identifier)
            asyncio.run(self.execute(job, {**config, "target": job.target}, plan_id, result, directory))
        except asyncio.CancelledError:
            result["error"] = "任务已取消"
            result["stage"] = "canceled"
        except Exception as exc:
            result["error"] = str(exc)
        finally:
            if recording is not None:
                recording.send_signal(signal.SIGINT)
            try:
                (directory / "result.json").write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n")
            except OSError as exc:
                result.setdefault("error", str(exc))
            self.publish(result)
            with self.lock:
                self.job = None
            if recording is not None and (exit_code := recording.wait()) != 0:
                logging.warning("抓取任务 %s 的导航速度记录退出码为 %s", job.identifier, exit_code)

    def publish(self, result, robot=None):
        fields = ("stage", "task_id", "target", "model_id", "model_source", "policy_task", "attempt", "decision", "reason", "error",
                  "gripper_stopped", "gripper_stop_error", "normal_confirmed", "wrist", "approach_phase", "edge_distance",
                  "approach_warning")
        payload = {field: result[field] for field in fields if field in result}
        delivery = result.get("delivery") or {}
        payload["delivery_status"] = delivery.get("status")
        payload["delivery_retried"] = delivery.get("retried", False)
        if "retreated_m" in delivery:
            payload["retreated_m"] = delivery["retreated_m"]
        with self.lock:
            payload["robot"] = dict(robot) if robot is not None else self.progress.get("robot", {})
            self.progress = payload

    async def execute(self, job, config, plan_id, result, directory):
        key = Path(config["deployment_key_file"]).read_text().strip()

        async with httpx.AsyncClient(timeout=5, trust_env=False) as client:
            navigation = WorkbenchNavigation(client, self.adapter, config["bxi"], plan_id, self.gripper, result, job.cancel)
            task = GraspTask(client, navigation, config, key, result, directory,
                             capture_prompt=partial(prompt_images, self.adapter.ownership.node),
                             cancel_requested=job.cancel.is_set)
            execution = asyncio.create_task(task.execute())
            try:
                while not execution.done():
                    self.publish(result, task.robot_status)
                    with self.adapter.lock:
                        preempted = self.adapter.estop_active or bool(self.adapter.control_state.get("stick_active"))
                    # Deployment handles operator termination at command boundaries.
                    cancel_now = job.cancel.is_set() and result["stage"] in (
                        "starting", "delivery_endpoint", "standby", "navigation", "table_approach",
                        "carry_retreat", "delivery_navigation")
                    if (cancel_now or preempted) and result["stage"] != "stop_gripper_control":
                        execution.cancel()
                        break
                    await asyncio.wait((execution,), timeout=.2)
                await execution
            finally:
                self.publish(result, task.robot_status)
