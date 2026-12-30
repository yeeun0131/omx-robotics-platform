"""Zero-dependency HTTP + 30Hz SSE Server for OMX Dr.Dart-Platform Teach Pendant.

Serves:
  - /               -> pendant/frontend/
  - /twin/...       -> twin_drawing/web/ (read-only mount)
  - /vendor/...     -> twin_drawing/web/vendor/ (read-only mount)
  - /models/...     -> twin_drawing/web/models/ (read-only mount)
  - /api/state      -> JSON snapshot
  - /api/events     -> Server-Sent Events stream (<= 30 Hz)
  - /api/control/power, /api/jog/*, /api/motion/*, /api/poses, /api/workcell
"""

from __future__ import annotations

import argparse
import json
import mimetypes
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Optional, Tuple
from urllib.parse import unquote, urlparse

from .controller import PendantController, detect_lan_ips

PENDANT_ROOT = Path(__file__).resolve().parents[2]
OMX_ROOT = PENDANT_ROOT.parent
FRONTEND_DIR = PENDANT_ROOT / "frontend"
OMX_WEB_DIR = OMX_ROOT / "twin_drawing" / "web"
VENDOR_DIR = OMX_WEB_DIR / "vendor"
MODELS_DIR = OMX_WEB_DIR / "models"

mimetypes.add_type("application/javascript", ".js")
mimetypes.add_type("application/manifest+json", ".json")
mimetypes.add_type("application/octet-stream", ".stl")
mimetypes.add_type("application/xml", ".urdf")


def _safe_resolve(base_dir: Path, rel_path: str) -> Optional[Path]:
    base = base_dir.resolve()
    target = (base / rel_path.lstrip("/")).resolve()
    try:
        target.relative_to(base)
    except ValueError:
        return None
    return target if target.is_file() else None


class PendantHandler(BaseHTTPRequestHandler):
    controller: PendantController

    def log_message(self, format: str, *args) -> None:  # noqa: A002
        return

    def _send_json(self, code: int, payload: dict) -> None:
        raw = json.dumps(payload, ensure_ascii=False).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(raw)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(raw)

    def _serve_file(self, path: Path) -> None:
        ctype, _ = mimetypes.guess_type(str(path))
        if path.suffix == ".urdf":
            ctype = "text/xml; charset=utf-8"
        elif path.suffix == ".js":
            ctype = "application/javascript; charset=utf-8"
        elif path.suffix == ".css":
            ctype = "text/css; charset=utf-8"
        elif path.suffix == ".html":
            ctype = "text/html; charset=utf-8"
        elif not ctype:
            ctype = "application/octet-stream"
        data = path.read_bytes()
        self.send_response(200)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-cache")
        self.end_headers()
        self.wfile.write(data)

    def _serve_sse(self) -> None:
        self.send_response(200)
        self.send_header("Content-Type", "text/event-stream; charset=utf-8")
        self.send_header("Cache-Control", "no-cache")
        self.send_header("Connection", "keep-alive")
        self.send_header("X-Accel-Buffering", "no")
        self.end_headers()
        last_seq = -1
        last_emit = 0.0
        try:
            while True:
                snap = self.controller.wait_for_update(last_seq, timeout=1.0)
                now = time.monotonic()
                if snap["seq"] == last_seq:
                    # Keepalive comment so tablet proxies never drop stream
                    self.wfile.write(b": keepalive\n\n")
                    self.wfile.flush()
                    continue
                wait = (1.0 / 30.0) - (now - last_emit)
                if wait > 0:
                    time.sleep(wait)
                    snap = self.controller.snapshot()
                last_seq = snap["seq"]
                last_emit = time.monotonic()
                msg = f"data: {json.dumps(snap, ensure_ascii=False)}\n\n".encode("utf-8")
                self.wfile.write(msg)
                self.wfile.flush()
        except (BrokenPipeError, ConnectionResetError, OSError):
            return

    def do_GET(self) -> None:
        parsed = urlparse(self.path)
        route = unquote(parsed.path)

        if route == "/api/state":
            return self._send_json(200, self.controller.snapshot())
        if route == "/api/events":
            return self._serve_sse()
        if route in ("/events", "/twin/events"):
            return self._serve_twin_events()
        if route == "/api/studio/status":
            if self.controller.studio:
                return self._send_json(200, self.controller.studio.get_status())
            return self._send_json(200, {"ok": False, "containers": [], "logs": []})
        if route == "/api/vision/frame.jpg":
            data = self.controller.vision.frame_jpeg()
            if data is None:
                return self.send_error(503, "no camera frame")
            self.send_response(200)
            self.send_header("Content-Type", "image/jpeg")
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(data)
            return

        if route in ("/twin", "/twin/"):
            f = _safe_resolve(OMX_WEB_DIR, "index.html")
            return self._serve_file(f) if f else self.send_error(404)
        if route.startswith("/twin/"):
            f = _safe_resolve(OMX_WEB_DIR, route[len("/twin/"):])
            return self._serve_file(f) if f else self.send_error(404)
        if route.startswith("/vendor/"):
            f = _safe_resolve(VENDOR_DIR, route[len("/vendor/"):])
            return self._serve_file(f) if f else self.send_error(404)
        if route.startswith("/models/"):
            f = _safe_resolve(MODELS_DIR, route[len("/models/"):])
            return self._serve_file(f) if f else self.send_error(404)

        rel = "index.html" if route in ("", "/") else route.lstrip("/")
        f = _safe_resolve(FRONTEND_DIR, rel)
        return self._serve_file(f) if f else self.send_error(404)

    def _serve_twin_events(self) -> None:
        hub = self.controller.twin_hub
        self.send_response(200)
        self.send_header("Content-Type", "text/event-stream; charset=utf-8")
        self.send_header("Cache-Control", "no-cache")
        self.send_header("Connection", "keep-alive")
        self.send_header("X-Accel-Buffering", "no")
        self.end_headers()
        seen = -1
        try:
            while True:
                with hub.cond:
                    hub.cond.wait_for(lambda: hub.seq != seen, timeout=2.0)
                    seen = hub.seq
                    body = hub.snapshot()
                self.wfile.write(f"data: {body}\n\n".encode("utf-8"))
                self.wfile.flush()
        except (BrokenPipeError, ConnectionResetError, OSError):
            return

    def do_POST(self) -> None:
        route = urlparse(self.path).path
        is_studio = route.startswith("/api/studio/")
        if is_studio:
            if self.headers.get("X-OMX-Twin") != "1" and self.headers.get("X-OMX-Pendant") != "1":
                return self._send_json(403, {"ok": False, "message": "Missing X-OMX-Twin header"})
        elif self.headers.get("X-OMX-Pendant") != "1":
            return self._send_json(403, {"ok": False, "message": "Missing X-OMX-Pendant header"})

        raw_len = min(int(self.headers.get("Content-Length", 0) or 0), 200_000)
        try:
            body = json.loads(self.rfile.read(raw_len) or b"{}")
        except ValueError:
            return self._send_json(400, {"ok": False, "message": "Invalid JSON"})

        if is_studio:
            studio = self.controller.studio
            if not studio:
                return self._send_json(503, {"ok": False, "message": "StudioManager가 로드되지 않았습니다."})
            sub = route[len("/api/studio/"):]
            if sub == "bridge":
                st = studio.set_bridge(bool(body.get("enabled", True)), body.get("container"))
                return self._send_json(200, {"ok": True, "status": st})
            handlers = {
                "docker_start": studio.handle_docker_start,
                "terminal": studio.handle_terminal,
                "draw": studio.handle_draw,
                "trail": studio.handle_trail,
                "quick_action": studio.handle_quick_action,
                "estop": studio.handle_estop,
                "resume": studio.handle_resume,
            }
            fn = handlers.get(sub)
            if not fn:
                return self.send_error(404)
            ok, msg = fn(body)
            return self._send_json(200 if ok else 400, {"ok": ok, "message": msg})

        ctrl = self.controller
        ok, msg = False, "알 수 없는 요청"

        if route == "/api/control/power":
            action = str(body.get("action", ""))
            val = body.get("value")
            if action == "servo":
                ok, msg = ctrl.set_servo(bool(val))
            elif action == "op_mode":
                ok, msg = ctrl.set_op_mode(str(val))
            elif action == "real_mode":
                ok, msg = ctrl.set_real_mode(bool(val))
            elif action == "estop":
                ok, msg = ctrl.trigger_estop()
            elif action == "estop_reset":
                ok, msg = ctrl.reset_estop()
            elif action == "clear_safe_stop":
                ok, msg = ctrl.clear_safe_stop()
            elif action == "speed":
                ok, msg = ctrl.set_speed_override(float(val))
            elif action == "gripper":
                ok, msg = ctrl.set_gripper(float(val))
            elif action == "align":
                ok, msg = ctrl.align_action(str(val))
            elif action == "backdrive_read":
                ok, msg = ctrl.read_backdrive_pose()
            elif action == "clear_logs":
                ctrl.clear_logs()
                ok, msg = True, "로그 지움"

        elif route == "/api/jog/start":
            ok, msg = ctrl.jog_start(
                str(body.get("kind", "joint")),
                int(body.get("axis", 0)),
                float(body.get("direction", 1.0)),
                str(body.get("ref_frame", "Base")),
            )
        elif route == "/api/jog/heartbeat":
            ok, msg = ctrl.jog_heartbeat()
        elif route == "/api/jog/stop":
            ok, msg = ctrl.jog_stop(str(body.get("reason", "")))
        elif route == "/api/jog/step":
            ok, msg = ctrl.jog_step(
                str(body.get("kind", "joint")),
                int(body.get("axis", 0)),
                float(body.get("direction", 1.0)),
                float(body.get("step", 5.0)),
                str(body.get("ref_frame", "Base")),
            )

        elif route == "/api/motion/move_pose":
            mode = str(body.get("mode", "movej")).lower()
            vel = body.get("vel")
            acc = body.get("acc")
            mod = str(body.get("mod", "ABS"))
            ref_frame = str(body.get("ref_frame", "Base"))
            if body.get("name"):
                ok, msg = ctrl.move_to_pose_name(str(body["name"]), mode=mode, vel=vel, acc=acc)
            elif body.get("q_deg"):
                ok, msg = ctrl.start_movej(
                    body["q_deg"],
                    grip_deg=body.get("grip_deg"),
                    vel_deg_s=float(vel) if vel is not None else 60.0,
                    acc_deg_s2=float(acc) if acc is not None else 120.0,
                    label="Direct posj",
                )
            elif body.get("posx"):
                ok, msg = ctrl.move_to_task_pose(
                    body["posx"],
                    ref_frame=ref_frame,
                    label="Direct posx",
                    mode=mode,
                    mod=mod,
                    vel=vel,
                    acc=acc,
                )
            else:
                ok, msg = False, "목표 포즈(name / q_deg / posx)가 없습니다."
        elif route == "/api/motion/halt":
            ok, msg = ctrl.halt_motion(str(body.get("action", "stop")))

        elif route == "/api/program":
            act = str(body.get("action", ""))
            extra = {}
            if act == "list":
                extra["programs"] = ctrl.list_programs()
                ok, msg = True, "목록 조회 완료"
            elif act == "load":
                ok, msg = ctrl.load_program(str(body.get("name", "")))
            elif act == "save":
                ok, msg = ctrl.save_program(body.get("program", {}))
            elif act == "delete":
                ok, msg = ctrl.delete_program(str(body.get("name", "")))
            elif act == "compile_script":
                ok, msg = ctrl.compile_program_script(str(body.get("script", "")), body.get("vendor"))
            elif act == "export_script":
                script, lmap = ctrl.export_program_script(body.get("vendor"))
                extra["script"] = script
                extra["line_map"] = lmap
                ok, msg = True, "스크립트 변환 완료"
            elif act == "play":
                with ctrl._lock:
                    ok, msg = ctrl.runner.start()
                    ctrl._notify()
            elif act == "pause":
                with ctrl._lock:
                    ok, msg = ctrl.runner.pause()
                    ctrl._notify()
            elif act == "stop":
                ok, msg = ctrl.halt_motion("stop")
            elif act == "step":
                with ctrl._lock:
                    ok, msg = ctrl.runner.step_once()
                    ctrl._notify()
            elif act == "set_repeat":
                with ctrl._lock:
                    ctrl.runner.repeat_mode = bool(body.get("value", False))
                    ctrl._notify()
                    ok, msg = True, f"반복 모드: {'연속' if ctrl.runner.repeat_mode else '1회'}"
            else:
                return self._send_json(400, {"ok": False, "message": f"Unknown program action: {act}"})
            return self._send_json(200 if ok else 400, {"ok": ok, "message": msg, "state": ctrl.snapshot(), **extra})

        elif route == "/api/vision":
            ok, msg, extra = ctrl.vision_action(str(body.get("action", "")), body)
            return self._send_json(200 if ok else 400, {"ok": ok, "message": msg, "result": extra, "state": ctrl.snapshot()})

        elif route == "/api/policy":
            ok, msg = ctrl.policy_action(str(body.get("action", "")), body)

        elif route == "/api/bringup":
            ok, msg = ctrl.bringup_action(str(body.get("action", "")), body)

        elif route == "/api/io":
            ok, msg = ctrl.io_action(
                str(body.get("action", "")), body.get("ch", 1), body.get("val"),
                str(body.get("text", "")), str(body.get("kind", "DO")),
            )

        elif route == "/api/poses":
            act = str(body.get("action", "save"))
            if act == "save":
                ok, msg = ctrl.save_pose(
                    str(body.get("name", "")),
                    body.get("q_deg"),
                    body.get("grip_deg"),
                    str(body.get("comment", "")),
                )
            elif act == "delete":
                ok, msg = ctrl.delete_pose(str(body.get("name", "")))
            elif act == "rename":
                ok, msg = ctrl.rename_pose(str(body.get("old_name", "")), str(body.get("new_name", "")))

        elif route == "/api/workcell":
            act = str(body.get("action", ""))
            if act == "set_tcp":
                ok, msg = ctrl.set_active_tcp(str(body.get("name", "")))
            elif act == "save_tcp":
                ok, msg = ctrl.save_tcp(
                    str(body.get("name", "")),
                    body.get("xyz_mm", [0.0, 0.0, 0.0]),
                    body.get("rpy_deg", [0.0, 0.0, 0.0]),
                )
            elif act == "set_user_frame":
                ok, msg = ctrl.set_user_frame(
                    str(body.get("name", "User_Workbench")),
                    body.get("origin_mm", [0.0, 0.0, 0.0]),
                    body.get("rpy_deg", [0.0, 0.0, 0.0]),
                )
            elif act == "teach_user_origin":
                ok, msg = ctrl.teach_user_origin_from_current()
            elif act == "update_safety":
                ok, msg = ctrl.update_safety(body.get("updates", {}))
        else:
            return self._send_json(404, {"ok": False, "message": f"Unknown route: {route}"})

        return self._send_json(200 if ok else 400, {"ok": ok, "message": msg, "state": ctrl.snapshot()})


def make_server(host: str, port: int, controller: Optional[PendantController] = None) -> Tuple[ThreadingHTTPServer, PendantController]:
    ctrl = controller or PendantController(port=port)

    class BoundHandler(PendantHandler):
        pass

    BoundHandler.controller = ctrl
    ThreadingHTTPServer.daemon_threads = True
    httpd = ThreadingHTTPServer((host, port), BoundHandler)
    return httpd, ctrl


def main() -> None:
    ap = argparse.ArgumentParser(description="OMX Dr.Dart-Platform Teach Pendant Server")
    ap.add_argument("--host", default="0.0.0.0", help="Bind address (default 0.0.0.0 for tablet Wi-Fi)")
    ap.add_argument("--port", type=int, default=8100, help="HTTP port (default 8100)")
    ap.add_argument("--local-only", action="store_true", help="Bind to 127.0.0.1 only")
    args = ap.parse_args()

    host = "127.0.0.1" if args.local_only else args.host
    try:
        httpd, ctrl = make_server(host, args.port)
    except OSError as exc:
        raise SystemExit(f"포트 {args.port} 바인딩 실패: {exc}")

    print("=" * 60, flush=True)
    print("  OMX Dr.Dart-Platform Teach Pendant (Phase 1)", flush=True)
    print("=" * 60, flush=True)
    print(f"  PC 브라우저    : http://localhost:{args.port}", flush=True)
    if host == "0.0.0.0":
        ips = detect_lan_ips()
        for ip in ips:
            print(f"  태블릿 Wi-Fi  : http://{ip}:{args.port}", flush=True)
        if not ips:
            print("  태블릿 Wi-Fi  : http://<PC_IP>:" + str(args.port), flush=True)
    print("  종료           : Ctrl+C", flush=True)
    print("=" * 60, flush=True)

    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        print("\n종료 중...", flush=True)
    finally:
        ctrl.shutdown()
        httpd.server_close()


if __name__ == "__main__":
    main()
