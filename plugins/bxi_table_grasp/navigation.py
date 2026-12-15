"""BXI RC navigation status and deployment handoff."""

import asyncio
import base64
from contextlib import asynccontextmanager
import hashlib
import hmac
import json
import secrets
import time
from urllib.parse import quote, urlencode

import httpx
import websockets


NORMAL = "com.bxi.basic_actions/normal"
DEPLOYMENT = "com.bxi.model_deployment/deployment"


class TourFailure(RuntimeError):
    def __init__(self, status):
        self.status = status
        super().__init__(f"BXI 巡游未完成：{status.get('error_code') or status['state']}")


class BxiNavigation:
    def __init__(self, client, config, robot_ip, device_key):
        self.client = client
        self.config = config
        self.robot_ip = robot_ip
        self.device_key = device_key

    def signed_query(self, scope, **fields):
        identity = {
            "user_id": str(self.config["user_id"]), "sn": self.config["sn"],
            "ts": str(time.time_ns() // 1_000_000), "nonce": secrets.token_urlsafe(18),
        }
        message = "|".join((scope, *identity.values()))
        sig = hmac.digest(self.device_key, message.encode(), "sha256")
        return urlencode({**identity, **fields, "sig": base64.b64encode(sig).decode("ascii")})

    async def get(self, path):
        return await self.http_request("GET", path)

    async def http_request(self, method, path, payload=None):
        body = b"" if payload is None else json.dumps(payload, ensure_ascii=False, separators=(",", ":")).encode()
        scope = f"http.v2|{method}|{path}|{hashlib.sha256(body).hexdigest()}"
        query = self.signed_query(scope, auth_v="2")
        try:
            response = await self.client.request(method, f"http://{self.robot_ip}:8082{path}?{query}",
                                                 content=body, headers={"Content-Type": "application/json"})
            response.raise_for_status()
            return response.json() if response.content else None
        except httpx.HTTPStatusError as exc:
            raise RuntimeError(f"BXI {path} 返回 HTTP {exc.response.status_code}") from None
        except httpx.RequestError:
            raise RuntimeError(f"BXI {path} 连接失败") from None

    def matches(self, status, total, target):
        return (status.get("map_id") == target["map_id"]
                and (status.get("route_id") or "default") == target["route_id"]
                and status.get("total") == total)

    @asynccontextmanager
    async def control_socket(self):
        query = self.signed_query("ws", client_id="table_grasp_" + secrets.token_hex(4))
        try:
            socket = await websockets.connect(f"ws://{self.robot_ip}:8081/?{query}", open_timeout=5)
        except (OSError, asyncio.TimeoutError, websockets.WebSocketException):
            raise RuntimeError("BXI 控制 WebSocket 连接失败") from None
        try:
            yield socket
        except websockets.WebSocketException:
            raise RuntimeError("BXI 控制 WebSocket 已断开") from None
        finally:
            async def drain_messages():
                async for _ in socket:
                    pass

            # Queued telemetry can pause reads and block the peer's close frame.
            reader = asyncio.create_task(drain_messages())
            try:
                await socket.close()
            finally:
                reader.cancel()
                await asyncio.gather(reader, return_exceptions=True)

    @asynccontextmanager
    async def tour_socket(self):
        async with self.control_socket() as socket:
            async def keepalive():
                while True:
                    await asyncio.sleep(1)
                    await socket.send('{"type":"ping"}')

            # BXI checks JSON pings, independently of WebSocket protocol pings.
            await socket.send('{"type":"ping"}')
            heartbeat = asyncio.create_task(keepalive())
            try:
                yield socket
            finally:
                heartbeat.cancel()
                await asyncio.gather(heartbeat, return_exceptions=True)

    async def require_localized(self, map_id):
        runtime = await self.get("/api/v1/runtime/status")
        if (runtime.get("active_map_id") != map_id
                or runtime.get("localized") is not True or runtime.get("driver_healthy") is not True):
            raise RuntimeError("请先在 BXI App 激活目标地图并完成重定位")

    async def wait_for_table(self):
        map_id, route_id = (quote(self.config[name], safe="") for name in ("map_id", "route_id"))
        route = await self.get(f"/api/v1/maps/{map_id}/routes/{route_id}")
        waypoints = route["waypoints"]
        if not waypoints or waypoints[-1]["id"] != self.config["waypoint_id"]:
            raise RuntimeError("请把目标桌子设为 BXI 路线的末站")
        await self.require_localized(self.config["map_id"])
        async with self.tour_socket() as socket:
            baseline = await self.get("/api/v1/tour/status")
            if baseline.get("state") in ("running", "starting", "paused"):
                raise RuntimeError("当前有巡游任务，请在开始新一轮导览前启动插件")
            print(f"已监听 BXI，请在 App 启动路线 {self.config['route_id']}", flush=True)
            try:
                await asyncio.wait_for(self.wait_for_tour(socket, len(waypoints)), self.config["arrival_timeout_s"])
            except asyncio.TimeoutError:
                raise TimeoutError("等待目标桌子到达超时") from None

    async def resolve_delivery(self, names):
        map_id, route_id, waypoint = await self.resolve_delivery_waypoint(names)
        return {"map_id": map_id, "route_id": route_id, "waypoint_ids": [waypoint["id"]], "loop": False}

    async def resolve_delivery_waypoint(self, names):
        def unique(items, name, kind):
            candidates = [item for item in items if item.get("name", item.get("id")) == name]
            if len(candidates) != 1:
                raise RuntimeError(f"BXI {kind} {name} 的匹配数为 {len(candidates)}")
            return candidates[0]["id"]

        listing = await self.get("/api/v1/maps")
        map_id = unique(listing["maps"] if isinstance(listing, dict) else listing, names["map_name"], "地图")
        prefix = f"/api/v1/maps/{quote(map_id, safe='')}/routes"
        routes = await self.get(prefix)
        route_id = unique(routes["routes"], names["route_name"], "路线")
        route = await self.get(f"{prefix}/{quote(route_id, safe='')}")
        if len(route["waypoints"]) != 1:
            raise RuntimeError(f"BXI 搬运路线 {names['route_name']} 需要只有一个目标点")
        await self.require_localized(map_id)
        return map_id, route_id, route["waypoints"][0]

    def delivery_retryable(self, status, target):
        return (self.matches(status, 1, target) and status.get("state") == "error"
                and status.get("current_idx") == 0
                and status.get("error_code") == f"execution_failed:{target['waypoint_ids'][0]}")

    async def retry_delivery(self, target):
        await self.require_localized(target["map_id"])
        current = await self.get("/api/v1/tour/status")
        if not self.delivery_retryable(current, target):
            return False
        await self.http_request("POST", "/api/v1/tour/retry")
        return True

    async def run_delivery(self, target, *, on_retry=None):
        await self.wait_for_delivery_localization(target["map_id"])
        async with self.tour_socket() as socket:
            baseline = await self.get("/api/v1/tour/status")
            if baseline.get("state") in ("running", "starting", "paused"):
                raise RuntimeError("BXI 已有巡游任务")
            retry_requested = False
            try:
                deadline = time.monotonic() + self.config["arrival_timeout_s"]
                await self.http_request("POST", "/api/v1/tour/start", target)
                try:
                    await asyncio.wait_for(self.wait_for_tour(socket, 1, target), deadline - time.monotonic())
                except TourFailure as exc:
                    if time.monotonic() >= deadline or not self.delivery_retryable(exc.status, target):
                        raise
                    retry_requested = True
                    if not await self.retry_delivery(target):
                        raise
                    if on_retry is not None:
                        on_retry()
                    await asyncio.wait_for(self.wait_for_tour(socket, 1, target), deadline - time.monotonic())
            except BaseException as exc:
                try:
                    current = await self.get("/api/v1/tour/status")
                    pending_retry = retry_requested and self.delivery_retryable(current, target)
                    if self.matches(current, 1, target) and (
                            pending_retry or current.get("state") in ("running", "starting", "paused")):
                        await self.http_request("POST", "/api/v1/tour/stop")
                except Exception as stop_error:
                    raise RuntimeError(f"搬运导航异常：{exc}。取消请求也未确认：{stop_error}") from exc
                if isinstance(exc, asyncio.TimeoutError):
                    raise TimeoutError("等待搬运导航到达超时") from None
                raise

    async def wait_for_delivery_localization(self, map_id):
        deadline = time.monotonic() + self.config["arrival_timeout_s"]
        while True:
            runtime = await self.get("/api/v1/runtime/status")
            active_map = runtime.get("active_map_id")
            if active_map != map_id:
                raise RuntimeError("当前地图的定位会话已停止" if not active_map else "当前激活地图已变更，搬运已暂停")
            if runtime.get("driver_healthy") is not True:
                raise RuntimeError("当前地图的雷达定位不可用，搬运已暂停")
            if runtime.get("localized") is True:
                return
            if time.monotonic() >= deadline:
                raise TimeoutError("当前地图的定位尚未恢复，搬运已暂停")
            await asyncio.sleep(.25)

    async def wait_for_tour(self, socket, total, target=None):
        target = target or self.config
        started = False
        final_leg = False
        navigating = False
        arrived = False
        while True:
            packet = await socket.recv()
            if not isinstance(packet, str):
                continue
            message = json.loads(packet)
            kind = message.get("type")
            if kind not in ("nav.status", "nav.tour.status"):
                continue
            status = message["payload"]
            state = status.get("state")
            if kind == "nav.status":
                if final_leg and navigating and state == "succeeded":
                    arrived = True
                elif final_leg and state in ("starting", "pursuing", "navigating", "blocked"):
                    navigating = True
                    arrived = False
                elif state in ("failed", "canceled"):
                    navigating = arrived = False
                continue
            if self.matches(status, total, target):
                if state == "running":
                    started = True
                    final_leg = status.get("current_idx") == total - 1
                    if not final_leg:
                        navigating = arrived = False
                elif started and state == "finished":
                    if arrived:
                        return
                    raise RuntimeError("BXI 路线结束，但未收到本轮末站航点的到达确认")
                elif started and state in ("error", "failed", "canceled", "cancelled", "stopped", "idle"):
                    raise TourFailure(status)
            elif started and state != "paused":
                raise RuntimeError("BXI 当前巡游任务已变更")

    @asynccontextmanager
    async def handoff(self):
        if self.config["activate_via"] == "waypoint":
            # BXI executes the configured action before finishing the tour.
            yield
            return
        async with self.control_socket() as socket:
            seq = 0

            async def send(kind, payload):
                nonlocal seq
                seq += 1
                await socket.send(json.dumps({"type": kind, "ts": time.time_ns() // 1_000_000,
                                              "seq": seq, "payload": payload}))

            async def controller_state():
                while True:
                    frame = await socket.recv()
                    if not isinstance(frame, str):
                        continue
                    packet = json.loads(frame)
                    if packet.get("type") == "control.state":
                        payload = packet["payload"]
                        current = payload.get("current")
                        name = current.get("name") if isinstance(current, dict) else current or payload.get("current_state")
                        if isinstance(name, str) and payload.get("sm_alive") is not False and not payload.get("in_transition"):
                            return name

            async def pulse(kind, payload):
                while True:
                    await send(kind, payload)
                    await asyncio.sleep(0.25)

            state = await asyncio.wait_for(controller_state(), timeout=5)
            if state != NORMAL:
                raise RuntimeError(f"BXI 当前状态 {state}，部署入口要求 {NORMAL}")
            neutral = {"vx": 0.0, "vy": 0.0, "wz": 0.0, "mode": "manual"}
            await send("control.cmd_vel", {**neutral, "btn_10": 0})
            await asyncio.sleep(0.1)
            press = asyncio.create_task(pulse("control.cmd_vel", {**neutral, "btn_10": 21}))
            try:
                async def wait_deployment():
                    while await controller_state() != DEPLOYMENT:
                        pass

                await asyncio.wait_for(wait_deployment(), timeout=self.config["deployment_timeout_s"])
            finally:
                press.cancel()
                await asyncio.gather(press, return_exceptions=True)
                await send("control.cmd_vel", {**neutral, "btn_10": 0})
            keepalive = asyncio.create_task(pulse("control.heartbeat", {}))
            try:
                yield
            finally:
                keepalive.cancel()
                await asyncio.gather(keepalive, return_exceptions=True)
