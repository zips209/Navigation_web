"""BXI navigation HTTP client; reads credentials locally without logging them."""
from __future__ import annotations

import argparse
from array import array
import base64
import gzip
import hashlib
import hmac
import json
import secrets
import sys
import time
from pathlib import Path
from urllib.error import HTTPError
from urllib.parse import urlencode, urlsplit
from urllib.request import Request, build_opener, ProxyHandler


class ApiError(RuntimeError):
    def __init__(self, status: int, payload):
        self.status = status
        self.payload = payload
        super().__init__(f"HTTP {status}: {payload}")


def decode_grid(payload):
    """Decode nav.map data to signed occupancy values (-1, 0..100)."""
    return array("b", gzip.decompress(base64.b64decode(payload["data_b64"])))


def decode_cloud(payload):
    """Decode nav.cloud to flat float32 values: x0,y0,z0,x1,y1,z1,..."""
    values = array("f")
    values.frombytes(gzip.decompress(base64.b64decode(payload["xyz_b64"])))
    if sys.byteorder != "little":
        values.byteswap()
    return values


class NavigationClient:
    client_id = "bxi-navigation-web"

    def __init__(self, host="127.0.0.1", credentials="/var/lib/bxi/binding.json"):
        record = json.loads(Path(credentials).read_text())
        self.host = host
        self.user_id = str(record["owner_user_id"])
        self.sn = record["sn"]
        self._key = bytes.fromhex(record["device_key_hex"])
        self._http = build_opener(ProxyHandler({}))

    def _auth(self, method=None, path=None, body=b""):
        ts = str(int(time.time() * 1000))
        nonce = secrets.token_hex(16)
        identity = f"{self.user_id}|{self.sn}|{ts}|{nonce}"
        message = (
            f"http.v2|{method}|{path}|{hashlib.sha256(body).hexdigest()}|{identity}"
            if method else f"ws|{identity}"
        )
        query = dict(user_id=self.user_id, sn=self.sn, ts=ts, nonce=nonce)
        query["sig"] = base64.b64encode(
            hmac.new(self._key, message.encode(), hashlib.sha256).digest()
        ).decode()
        if method:
            query["auth_v"] = "2"
        return query

    def request(self, method: str, path: str, payload=None, timeout=180):
        method = method.upper()
        body = b"" if payload is None else json.dumps(
            payload, ensure_ascii=False, separators=(",", ":"), allow_nan=False
        ).encode()
        signed_path = urlsplit(path).path
        auth = urlencode(self._auth(method, signed_path, body))
        url = f"http://{self.host}:8082{path}{'&' if '?' in path else '?'}{auth}"
        req = Request(url, data=body if payload is not None else None,
                      method=method, headers={"Content-Type": "application/json"})
        try:
            with self._http.open(req, timeout=timeout) as response:
                raw = response.read()
                if not raw:
                    return {}
                return json.loads(raw) if "json" in response.headers.get("Content-Type", "") else raw
        except HTTPError as exc:
            raw = exc.read()
            try:
                payload = json.loads(raw)
            except ValueError:
                payload = raw.decode(errors="replace")
            raise ApiError(exc.code, payload) from None

    def status(self):
        return self.request("GET", "/api/v1/runtime/status")

    def maps(self):
        return self.request("GET", "/api/v1/maps")

    def mapping_start(self, base_map_id=None):
        return self.request("POST", "/api/v1/mapping/start",
                            {"base_map_id": base_map_id} if base_map_id else {})

    def mapping_save(self, name):
        return self.request("POST", "/api/v1/mapping/save", {"name": name})

    def mapping_stop(self):
        return self.request("POST", "/api/v1/mapping/stop", {})

    def set_mode(self, mode, map_id=""):
        return self.request("PUT", "/api/v1/runtime/mode", {"mode": mode, "map_id": map_id})

    def initial_pose(self, x, y, yaw):
        return self.request("POST", "/api/v1/nav/initial_pose", dict(x=x, y=y, yaw=yaw))

    def navigate(self, x, y, yaw=None):
        goal = dict(x=x, y=y)
        if yaw is not None:
            goal["yaw"] = yaw
        return self.request("POST", "/api/v1/nav/goal", goal)

    def cancel(self):
        return self.request("POST", "/api/v1/nav/cancel", {})

    def events(self, seconds=10):
        """Yield received JSON messages. Requires websocket-client."""
        import websocket
        auth = self._auth()
        auth["client_id"] = self.client_id
        ws = websocket.create_connection(
            f"ws://{self.host}:8081/?{urlencode(auth)}", timeout=2,
            http_no_proxy=[self.host],
        )
        ws.settimeout(.5)
        deadline = time.monotonic() + seconds if seconds is not None else float('inf')
        next_ping = 0
        try:
            while time.monotonic() < deadline:
                if time.monotonic() >= next_ping:
                    ws.send(json.dumps({'type': 'ping'}))
                    next_ping = time.monotonic() + 1
                try:
                    raw = ws.recv()
                except websocket.WebSocketTimeoutException:
                    continue
                if not raw:
                    break
                # This shared socket also carries binary robot telemetry;
                # navigation events are JSON text frames.
                if isinstance(raw, bytes):
                    continue
                yield json.loads(raw)
        finally:
            ws.close()


def main(client_type=NavigationClient):
    parser = argparse.ArgumentParser(description="BXI 建图导航接口客户端")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--credentials", default="/var/lib/bxi/binding.json")
    sub = parser.add_subparsers(dest="command", required=True)
    sub.add_parser("status")
    sub.add_parser("maps")
    req = sub.add_parser("request")
    req.add_argument("method", choices=["GET", "POST", "PUT", "DELETE"])
    req.add_argument("path")
    req.add_argument("--json", dest="body")
    req.add_argument("--output", help="保存地图缩略图等二进制响应")
    events = sub.add_parser("events")
    events.add_argument("--seconds", type=float, default=10)
    args = parser.parse_args()
    try:
        client = client_type(args.host, args.credentials)
        if args.command == "events":
            for event in client.events(args.seconds):
                if str(event.get("type", "")).startswith("nav."):
                    print(json.dumps(event, ensure_ascii=False), flush=True)
            return
        if args.command == "request":
            result = client.request(args.method, args.path,
                                    json.loads(args.body) if args.body is not None else None)
        else:
            result = getattr(client, args.command)()
        if isinstance(result, bytes):
            if args.command == "request" and args.output:
                Path(args.output).write_bytes(result)
                print(f"Saved {len(result)} bytes to {args.output}")
            else:
                print(f"Binary response: {len(result)} bytes; use --output to save")
        else:
            print(json.dumps(result, ensure_ascii=False, indent=2))
    except (ApiError, OSError, ValueError, KeyError) as exc:
        parser.exit(1, f"{exc}\n")


if __name__ == "__main__":
    main()
