"""LeRobot / Cyclo Intelligence ACT Policy Bridge for OMX Teach Pendant.

Connects our Teach Pendant (`RUN_POLICY` IR command & direct UI panel) to the
user's trained LeRobot ACT checkpoints (e.g., `act_stack_box_v2` / `060000`)
running inside the `cyclo_intelligence` + `lerobot_server` Docker containers.

Safety & Modes:
  - Virtual mode: runs a timed simulation of the selected ACT policy (no robot
    or Docker calls) so sequences can be tested safely offline.
  - Real mode: automatically calls `/policy/inference_command` inside the
    `cyclo_intelligence` container (`LOAD` -> `START` -> `PAUSE`/`RESUME`/`STOP`).
"""

from __future__ import annotations

import json
import os
import subprocess
import threading
import time
from pathlib import Path
from typing import Any, Callable, Dict, List, Optional, Tuple
from urllib.request import Request, urlopen

DEFAULT_MODEL_ROOT = Path(
    os.environ.get(
        "CYCLO_MODEL_ROOT",
        str(Path.home() / "cyclo_intelligence" / "docker" / "workspace" / "model" / "lerobot"),
    )
)
SUPERVISOR_URL = "http://127.0.0.1:7100"
CYCLO_CONTAINER = "cyclo_intelligence"


def discover_policies(model_root: Path = DEFAULT_MODEL_ROOT) -> List[Dict[str, Any]]:
    """Scan local Cyclo/LeRobot workspace for trained policy models & checkpoints."""
    out: List[Dict[str, Any]] = []
    if not model_root.is_dir():
        return out
    for model_dir in sorted(model_root.iterdir()):
        if not model_dir.is_dir():
            continue
        ckpt_root = model_dir / "checkpoints"
        ckpts: List[str] = []
        if ckpt_root.is_dir():
            for c in sorted(ckpt_root.iterdir(), reverse=True):
                if c.is_dir() and ((c / "pretrained_model").is_dir() or any(c.iterdir())):
                    ckpts.append(c.name)
        if ckpts:
            out.append({
                "name": model_dir.name,
                "checkpoints": ckpts,
                "latest": ckpts[0],
                "policy_id": "lerobot:act" if model_dir.name.startswith("act") else "lerobot:act",
            })
    return out


def container_model_path(model: str, checkpoint: str) -> str:
    return f"/workspace/model/lerobot/{model}/checkpoints/{checkpoint}/pretrained_model"


def _http_json(method: str, url: str, timeout: float = 2.0) -> Tuple[bool, Any]:
    try:
        req = Request(url, method=method)
        with urlopen(req, timeout=timeout) as r:
            return True, json.loads(r.read().decode("utf-8"))
    except Exception as exc:  # noqa: BLE001
        return False, str(exc)


class PolicyManager:
    """Manages ACT policy discovery and Virtual / Real (Cyclo) lifecycle."""

    def __init__(
        self,
        model_root: Path = DEFAULT_MODEL_ROOT,
        notify_cb: Callable[[], None] = lambda: None,
    ) -> None:
        self.model_root = Path(model_root)
        self._notify = notify_cb
        self._lock = threading.RLock()
        self.state: str = "IDLE"  # IDLE | LOADING | RUNNING | PAUSED | ERROR
        self.active_model: str = ""
        self.active_ckpt: str = ""
        self.publish_to_robot: bool = True
        self.mode: str = "Virtual"
        self.elapsed_s: float = 0.0
        self.duration_s: float = 0.0
        self.last_msg: str = ""
        self._cat_cache: Tuple[float, List[Dict[str, Any]]] = (0.0, [])
        self._svc_cache: Tuple[float, Dict[str, Any]] = (0.0, {"online": False, "orchestrator": "unknown"})

    def list_policies(self, force: bool = False) -> List[Dict[str, Any]]:
        now = time.monotonic()
        if not force and now - self._cat_cache[0] < 5.0:
            return self._cat_cache[1]
        items = discover_policies(self.model_root)
        self._cat_cache = (now, items)
        return items

    def cyclo_status(self, force: bool = False) -> Dict[str, Any]:
        now = time.monotonic()
        if not force and now - self._svc_cache[0] < 4.0:
            return self._svc_cache[1]
        ok, data = _http_json("GET", f"{SUPERVISOR_URL}/services", timeout=1.0)
        if not ok or not isinstance(data, dict):
            res = {"online": False, "orchestrator": "offline"}
        else:
            svcs = {s.get("name"): s.get("state", "unknown") for s in data.get("services", [])}
            res = {"online": True, "orchestrator": svcs.get("orchestrator", "unknown"), "services": svcs}
        self._svc_cache = (now, res)
        return res

    def _call_ros_inference(self, payload: Dict[str, Any], timeout: float = 20.0) -> Tuple[bool, str]:
        yaml_arg = json.dumps(payload, ensure_ascii=False)
        setup = (
            "export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-38} RMW_IMPLEMENTATION=rmw_zenoh_cpp; "
            "source /opt/ros/jazzy/setup.bash 2>/dev/null || true; "
            "source /root/ros2_ws/install/setup.bash 2>/dev/null || true; "
            f"timeout {max(3, int(timeout) - 2)} ros2 service call /policy/inference_command interfaces/srv/InferenceCommand '{yaml_arg}'"
        )
        cmd = ["docker", "exec", CYCLO_CONTAINER, "bash", "-c", setup]
        try:
            proc = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout, check=False)
        except FileNotFoundError:
            return False, "docker 명령을 찾을 수 없습니다."
        except subprocess.TimeoutExpired:
            return False, "Cyclo /policy/inference_command 응답 시간 초과 (ROS_DOMAIN_ID=38 / zenoh 확인 필요)"
        out = (proc.stdout or "") + "\n" + (proc.stderr or "")
        if "success=True" in out:
            return True, "OK"
        if proc.returncode != 0:
            tail = [ln.strip() for ln in out.splitlines() if ln.strip()][-2:]
            return False, " / ".join(tail) or f"종료 코드 {proc.returncode}"
        return False, (out.strip().splitlines()[-1] if out.strip() else "정책 서비스가 실패를 반환했습니다.")

    def _ensure_orchestrator(self) -> Tuple[bool, str]:
        st = self.cyclo_status(force=True)
        if not st["online"]:
            return False, "cyclo_intelligence 컨테이너(7100)에 연결할 수 없습니다."
        # Ensure full cyclo_intelligence Policy Runtime is up (hosts /policy/inference_command on domain 38)
        subprocess.run(
            ["docker", "exec", CYCLO_CONTAINER, "/command/s6-svc", "-u", "/run/service/cyclo_intelligence"],
            capture_output=True, text=True, timeout=5, check=False,
        )
        return True, "OK"

    def start(
        self,
        model: str,
        checkpoint: str = "",
        duration_s: float = 15.0,
        hw_mode: str = "Virtual",
        publish_to_robot: bool = True,
    ) -> Tuple[bool, str]:
        policies = self.list_policies(force=True)
        match = next((p for p in policies if p["name"] == model), None)
        if match and not checkpoint:
            checkpoint = match["latest"]
        if not checkpoint:
            checkpoint = "060000"
        dur = max(1.0, float(duration_s or 15.0))

        with self._lock:
            self.active_model = model
            self.active_ckpt = checkpoint
            self.publish_to_robot = bool(publish_to_robot)
            self.duration_s = dur
            self.elapsed_s = 0.0
            self.mode = hw_mode

        if hw_mode != "Real":
            with self._lock:
                self.state = "RUNNING"
                self.last_msg = f"[Virtual] ACT {model} ({checkpoint}) 시뮬레이션 실행 ({dur:.0f}s)"
            self._notify()
            return True, self.last_msg

        # Real hardware mode -> Cyclo /policy/inference_command LOAD + START
        with self._lock:
            self.state = "LOADING"
            self.last_msg = f"ACT 모델 로딩 중: {model} ({checkpoint})"
        self._notify()

        ok, msg = self._ensure_orchestrator()
        if not ok:
            with self._lock:
                self.state = "ERROR"
                self.last_msg = msg
            self._notify()
            return False, msg

        # Cleanly stop & unload any previously loaded policy in GPU memory before LOAD
        self._call_ros_inference({"command": 4}, timeout=5.0)  # STOP (ignore if idle)
        self._call_ros_inference({"command": 5}, timeout=8.0)  # UNLOAD (ignore if unloaded)

        mpath = container_model_path(model, checkpoint)
        ok, msg = self._call_ros_inference({
            "command": 0,  # LOAD
            "model_path": mpath,
            "robot_type": "omx_f",
            "policy_id": "lerobot:act",
            "publish_to_robot": bool(publish_to_robot),
            "initial_pose_sync": True,
            "initial_pose_sync_duration_s": 2.0,
        }, timeout=30.0)
        if not ok:
            with self._lock:
                self.state = "ERROR"
                self.last_msg = f"LOAD 실패: {msg}"
            self._notify()
            return False, self.last_msg

        ok, msg = self._call_ros_inference({"command": 1, "publish_to_robot": bool(publish_to_robot)}, timeout=10.0)  # START
        if not ok:
            with self._lock:
                self.state = "ERROR"
                self.last_msg = f"START 실패: {msg}"
            self._notify()
            return False, self.last_msg

        with self._lock:
            self.state = "RUNNING"
            self.last_msg = f"[Real] ACT {model} ({checkpoint}) 실행 중"
        self._notify()
        return True, self.last_msg

    def pause(self) -> Tuple[bool, str]:
        with self._lock:
            if self.state != "RUNNING":
                return True, f"현재 상태: {self.state}"
            self.state = "PAUSED"
            mode = self.mode
        if mode == "Real":
            self._call_ros_inference({"command": 2}, timeout=5.0)  # PAUSE
        self._notify()
        return True, "ACT 정책 일시정지"

    def resume(self) -> Tuple[bool, str]:
        with self._lock:
            if self.state != "PAUSED":
                return True, f"현재 상태: {self.state}"
            self.state = "RUNNING"
            mode = self.mode
        if mode == "Real":
            self._call_ros_inference({"command": 3, "publish_to_robot": self.publish_to_robot}, timeout=5.0)  # RESUME
        self._notify()
        return True, "ACT 정책 재개"

    def stop(self, reason: str = "", force_ros: bool = False, async_ros: bool = False) -> Tuple[bool, str]:
        with self._lock:
            was_active = self.state in ("LOADING", "RUNNING", "PAUSED")
            mode = self.mode
            self.state = "IDLE"
            self.elapsed_s = 0.0
            self.last_msg = reason or "정책 정지됨"
        if (was_active and mode == "Real") or force_ros:
            if async_ros:
                threading.Thread(
                    target=self._call_ros_inference,
                    args=({"command": 4}, 4.0),
                    daemon=True,
                ).start()
            else:
                self._call_ros_inference({"command": 4}, timeout=5.0)  # STOP
        self._notify()
        return True, self.last_msg

    def tick(self, dt: float) -> bool:
        """Advance timer; returns True when the active policy run finishes."""
        with self._lock:
            if self.state != "RUNNING":
                return False
            self.elapsed_s += dt
            done = self.duration_s > 0 and self.elapsed_s >= self.duration_s
        if done:
            self.stop(f"ACT {self.active_model} ({self.active_ckpt}) 완료")
            return True
        return False

    def snapshot(self) -> Dict[str, Any]:
        with self._lock:
            rem = max(0.0, self.duration_s - self.elapsed_s) if self.state in ("RUNNING", "PAUSED") else 0.0
            return {
                "state": self.state,
                "active_model": self.active_model,
                "active_ckpt": self.active_ckpt,
                "mode": self.mode,
                "elapsed_s": round(self.elapsed_s, 1),
                "duration_s": round(self.duration_s, 1),
                "remaining_s": round(rem, 1),
                "last_msg": self.last_msg,
                "models": self.list_policies(),
                "cyclo": self.cyclo_status(),
            }
