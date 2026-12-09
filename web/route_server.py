#!/usr/bin/env python3
"""Serve the route console and start the controller after route lock."""

from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from mimetypes import guess_type
from pathlib import Path
import json
import os
import queue
import subprocess
import sys
import threading
import time  # <-- MODIFIED
from urllib.parse import unquote, urlparse

ROOT = Path(__file__).resolve().parent.parent
ROUTE_FILE = Path(__file__).resolve().parent / "route.json"
CONTROLLER = ROOT / "control" / "px4_route_controller.py"
CLOUD_PREVIEW = ROOT / "control" / "cloud_preview.py"
STATE = {
    "route_locked": False,
    "flight_started": False,
    "flight_status": "idle",
    "phase": "waiting",
    "detail": "等待连接点云和 PX4",
    "vehicle_position": None,  # <-- MODIFIED
    "vehicle_position_time": 0.0,  # <-- MODIFIED
}
STATE_LOCK = threading.Lock()
EVENT_CLIENTS = set()
EVENT_LOCK = threading.Lock()


def publish_event(event):
    payload = json.dumps(event, ensure_ascii=False)
    with EVENT_LOCK:
        clients = tuple(EVENT_CLIENTS)
    for client in clients:
        try:
            client.put_nowait(payload)
        except queue.Full:
            try:
                client.get_nowait()
                client.put_nowait(payload)
            except (queue.Empty, queue.Full):
                pass


def state_snapshot():
    with STATE_LOCK:
        return dict(STATE)


class RouteHandler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    GET_FILES = {
        "/": ROOT / "web" / "route_planner.html",
        "/web/route_planner.html": ROOT / "web" / "route_planner.html",
        "/web/route-planner.js": ROOT / "web" / "route-planner.js",
        "/PX4-Autopilot/Tools/simulation/gz/worlds/walls.sdf":
            ROOT / "PX4-Autopilot" / "Tools" / "simulation" / "gz" / "worlds" / "walls.sdf",
    }

    def do_GET(self):
        path = unquote(urlparse(self.path).path)
        if path == "/api/route":
            if ROUTE_FILE.exists():
                self._bytes(200, ROUTE_FILE.read_bytes(), "application/json; charset=utf-8")
            else:
                self._json(404, {"error": "尚未保存航线"})
            return
        if path == "/api/state":
            self._json(200, state_snapshot())
            return
        if path == "/api/events":
            self._events()
            return
        file_path = self.GET_FILES.get(path)
        if file_path is None or not file_path.is_file():
            self.send_error(404)
            return
        content_type = guess_type(str(file_path))[0] or "application/octet-stream"
        if content_type.startswith("text/") or content_type in (
                "application/javascript", "application/xml"):
            content_type += "; charset=utf-8"
        self._bytes(200, file_path.read_bytes(), content_type)

    def do_POST(self):
        path = urlparse(self.path).path
        if path == "/api/telemetry":
            self._receive_telemetry()
        elif path == "/api/route":
            self._save_route()
        elif path == "/api/lock-route":
            self._lock_route()
        elif path == "/api/start-flight":
            self._start_flight()
        else:
            self.send_error(404)

    def _save_route(self):
        with STATE_LOCK:
            locked = STATE["route_locked"] or STATE["flight_started"]
        if locked:
            self._json(409, {"error": "航线已锁定，不能修改"})
            return
        try:
            route = self._read_json(1_000_000)
            if route.get("frame") != "gazebo_world" or route.get("coordinate_system") != "ENU":
                raise ValueError("路线坐标系必须是 Gazebo world ENU")
            points = route.get("route")
            if not isinstance(points, list) or len(points) < 2 or len(points) > 200:
                raise ValueError("路线必须包含 2 到 200 个点")
            for point in points:
                if not isinstance(point, dict) or not all(
                        isinstance(point.get(axis), (int, float)) for axis in ("x", "y")):
                    raise ValueError("路线点缺少有效的 x/y 坐标")
            temporary = ROUTE_FILE.with_suffix(".json.tmp")
            temporary.write_text(json.dumps(route, indent=2), encoding="utf-8")
            os.replace(temporary, ROUTE_FILE)
            self._json(200, {"saved": True, "path": "web/route.json"})
        except (ValueError, TypeError, json.JSONDecodeError) as error:
            self._json(400, {"error": str(error)})

    def _lock_route(self):
        if not ROUTE_FILE.is_file():
            self._json(409, {"error": "请先保存一条航线"})
            return
        with STATE_LOCK:
            if STATE["flight_started"]:
                self._json(409, {"error": "飞行已启动"})
                return
            route = json.loads(ROUTE_FILE.read_text(encoding="utf-8"))  # <-- MODIFIED
            position = STATE["vehicle_position"]  # <-- MODIFIED
            position_age = time.monotonic() - STATE["vehicle_position_time"]  # <-- MODIFIED
            route_start = route.get("start", {})  # <-- MODIFIED
            controller_start = route.get("route", [{}])[0]  # <-- MODIFIED
            if position is None or position_age > 1.5:  # <-- MODIFIED
                self._json(409, {"error": "PX4 当前位置数据已超时，请等待位置恢复后重试"})  # <-- MODIFIED
                return
            if (not all(isinstance(route_start.get(axis), (int, float)) for axis in ("x", "y"))
                    or not all(isinstance(controller_start.get(axis), (int, float))
                               for axis in ("x", "y"))
                    or abs(route_start["x"] - position["x"]) > 0.35
                    or abs(route_start["y"] - position["y"]) > 0.35
                    or abs(controller_start["x"] - position["x"]) > 0.35
                    or abs(controller_start["y"] - position["y"]) > 0.35):  # <-- MODIFIED
                self._json(409, {"error": "航线起点已偏离无人机当前位置，请重新确认"})  # <-- MODIFIED
                return
            STATE["route_locked"] = True
            snapshot = dict(STATE)
        publish_event({"type": "state", "state": snapshot})
        self._json(200, {"locked": True})

    def _start_flight(self):
        with STATE_LOCK:
            if not STATE["route_locked"] or not ROUTE_FILE.is_file():
                self._json(409, {"error": "请先确认并锁定航线"})
                return
            if STATE["flight_started"]:
                self._json(409, {"error": "本次会话已启动飞行，不能重复启动"})
                return
            STATE["flight_started"] = True
            STATE["flight_status"] = "starting"
            STATE["phase"] = "starting"
            STATE["detail"] = "正在启动 PX4 航线控制器"
            snapshot = dict(STATE)
        try:
            process = subprocess.Popen(
                [sys.executable, str(CONTROLLER), "--route", str(ROUTE_FILE),
                 "--arm", "--telemetry-url", f"http://127.0.0.1:{self.server.server_port}/api/telemetry",  # <-- MODIFIED
                 "--origin-x", os.environ.get("PX4_ORIGIN_X", "0"),
                 "--origin-y", os.environ.get("PX4_ORIGIN_Y", "0")],
                cwd=ROOT,
            )
        except OSError as error:
            with STATE_LOCK:
                STATE["flight_status"] = "error"
                STATE["detail"] = f"控制器启动失败：{error}"
                snapshot = dict(STATE)
            publish_event({"type": "state", "state": snapshot})
            self._json(500, {"error": snapshot["detail"]})
            return
        threading.Thread(target=self._watch_controller, args=(process,), daemon=True).start()
        publish_event({"type": "state", "state": snapshot})
        self._json(202, {"started": True})

    def _watch_controller(self, process):
        return_code = process.wait()
        if return_code == 0:  # <-- MODIFIED
            ROUTE_FILE.unlink(missing_ok=True)
        with STATE_LOCK:
            if return_code == 0:  # <-- MODIFIED
                STATE["route_locked"] = False
                STATE["flight_started"] = False
                STATE["flight_status"] = "idle"
                STATE["phase"] = "waiting"
                STATE["detail"] = "已降落，等待设置新的航线"
            else:
                STATE["flight_status"] = "error"
                STATE["detail"] = f"控制器已退出，退出码 {return_code}"
            snapshot = dict(STATE)
        publish_event({  # <-- MODIFIED
            "type": "session_reset" if return_code == 0 else "state",
            "state": snapshot,
        })

    def _receive_telemetry(self):
        try:
            telemetry = self._read_json(2_000_000)  # <-- MODIFIED: full depth frame payload
            with STATE_LOCK:
                position = telemetry.get("vehicle_position")  # <-- MODIFIED
                if (isinstance(position, dict)
                        and all(isinstance(position.get(axis), (int, float)) for axis in ("x", "y"))
                        and isinstance(telemetry.get("vehicle_position_age"), (int, float))
                        and telemetry["vehicle_position_age"] < 1.5):  # <-- MODIFIED
                    STATE["vehicle_position"] = position
                    STATE["vehicle_position_time"] = time.monotonic()
                STATE["phase"] = str(telemetry.get("phase", STATE["phase"]))
                STATE["detail"] = str(telemetry.get("detail", STATE["detail"]))
                if telemetry.get("flight_status"):
                    STATE["flight_status"] = str(telemetry["flight_status"])
                snapshot = dict(STATE)
            publish_event({"type": "telemetry", "state": snapshot, "frame": telemetry})
            self._json(200, {"received": True})
        except (ValueError, TypeError, json.JSONDecodeError) as error:
            self._json(400, {"error": str(error)})

    def _read_json(self, maximum):
        length = int(self.headers.get("Content-Length", "0"))
        if length <= 0 or length > maximum:
            raise ValueError("请求体为空或超过限制")
        return json.loads(self.rfile.read(length))

    def _events(self):
        client = queue.Queue(maxsize=2)
        with EVENT_LOCK:
            EVENT_CLIENTS.add(client)
        self.send_response(200)
        self.send_header("Content-Type", "text/event-stream; charset=utf-8")
        self.send_header("Cache-Control", "no-cache")
        self.send_header("Connection", "keep-alive")
        self.end_headers()
        try:
            initial = json.dumps({"type": "state", "state": state_snapshot()}, ensure_ascii=False)
            self.wfile.write(f"data: {initial}\n\n".encode("utf-8"))
            self.wfile.flush()
            while True:
                try:
                    payload = client.get(timeout=15)
                    self.wfile.write(f"data: {payload}\n\n".encode("utf-8"))
                except queue.Empty:
                    self.wfile.write(b": keepalive\n\n")
                self.wfile.flush()
        except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError, TimeoutError):
            pass
        finally:
            with EVENT_LOCK:
                EVENT_CLIENTS.discard(client)

    def _json(self, status, payload):
        self._bytes(status, json.dumps(payload, ensure_ascii=False).encode("utf-8"),
                    "application/json; charset=utf-8")

    def _bytes(self, status, encoded, content_type):
        self.send_response(status)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(encoded)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(encoded)

    def log_message(self, fmt, *args):
        # <-- MODIFIED
        if (args and str(args[0]).startswith("POST /api/telemetry ")
                and len(args) > 1 and str(args[1]).startswith("2")):
            return
        print("%s - %s" % (self.address_string(), fmt % args))


if __name__ == "__main__":
    server = ThreadingHTTPServer(("0.0.0.0", int(os.environ.get("PORT", "8000"))), RouteHandler)
    server.daemon_threads = True
    print(f"Route console: http://0.0.0.0:{server.server_port}/web/route_planner.html")
    cloud_preview = subprocess.Popen(
        [sys.executable, str(CLOUD_PREVIEW), "--telemetry-url",
         f"http://127.0.0.1:{server.server_port}/api/telemetry",  # <-- MODIFIED
         "--origin-x", os.environ.get("PX4_ORIGIN_X", "0"),
         "--origin-y", os.environ.get("PX4_ORIGIN_Y", "0")],
        cwd=ROOT,
    )
    try:
        server.serve_forever()
    finally:
        server.server_close()
        cloud_preview.terminate()
        try:
            cloud_preview.wait(timeout=3)
        except subprocess.TimeoutExpired:
            cloud_preview.kill()
