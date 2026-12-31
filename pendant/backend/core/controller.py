"""OMX Dr.Dart-Platform Controller: FSM, 100Hz Motion Engine, Watchdog & Persistence."""

from __future__ import annotations

import copy
import json
import math
import socket
import threading
import time
from collections import deque
from datetime import datetime
from pathlib import Path
from typing import Any, Deque, Dict, List, Optional, Sequence, Tuple

from ..hal.bringup_manager import BringupManager
from ..hal.hardware_hal import RealRosDockerBackend, VirtualBackend, find_openrb_ports, read_direct_dxl_pose
from ..hal.io_manager import IOManager
from ..integrations.policy_bridge import PolicyManager
from ..integrations.twin_bridge import TwinHubAdapter, load_studio_manager
from ..motion.dialects import SUPPORTED_VENDORS, ir_to_script, script_to_ir
from ..motion.kinematics import (
    DEFAULT_TCP_GRIPPER_MM,
    DEFAULT_TCP_PEN_MM,
    GRIPPER_LIMIT_DEG,
    JOINT_LIMITS_DEG,
    apply_task_delta,
    clamp,
    clamp_joints_deg,
    forward_kinematics,
    inverse_kinematics,
    lowest_point_mm,
    mat4_transform_pt,
    pose_in_frame,
    user_frame_matrix,
)
from ..motion.motion_planner import PlannedTrajectory, plan_movej, plan_movel
from ..vision.vision import VisionManager
from .program_runner import ProgramRunner

PENDANT_ROOT = Path(__file__).resolve().parents[2]
WORKCELL_PATH = PENDANT_ROOT / "data" / "workcell.json"
PROGRAMS_DIR = PENDANT_ROOT / "data" / "programs"

DEFAULT_WORKCELL: Dict[str, Any] = {
    "poses": {
        "P1_Home": {"q_deg": [0.0, -45.0, 45.0, 90.0, 0.0], "grip_deg": 45.0, "comment": "기본 대기 자세"},
        "P2_Zero": {"q_deg": [0.0, 0.0, 0.0, 0.0, 0.0], "grip_deg": 45.0, "comment": "관절 영점 자세"},
        "P3_Folded": {"q_deg": [0.0, -90.0, 90.0, 90.0, 0.0], "grip_deg": 45.0, "comment": "접힌 보관 자세"},
        "P4_Inspect_Ready": {"q_deg": [0.0, -18.0, 28.0, 80.0, 0.0], "grip_deg": 45.0, "comment": "비전 작업 준비 자세"},
    },
    "active_tcp": "Gripper_TCP",
    "tcps": {
        "Gripper_TCP": {"xyz_mm": list(DEFAULT_TCP_GRIPPER_MM), "rpy_deg": [0.0, 0.0, 0.0]},
        "Pen_TCP": {"xyz_mm": list(DEFAULT_TCP_PEN_MM), "rpy_deg": [0.0, 0.0, 0.0]},
    },
    "active_user_frame": "User_Workbench",
    "user_frames": {
        "User_Workbench": {"origin_mm": [150.0, 0.0, 10.0], "rpy_deg": [0.0, 0.0, 0.0]},
    },
    "safety": {
        "floor_z_mm": 5.0,
        "max_joint_vel_deg_s": 60.0,
        "require_3pe": False,
    },
    "ui": {
        "vendor": "doosan",
    },
    "io": {"labels": {"DI": {}, "DO": {}}},
    "vision": {},
}

# Jog base speeds at 100% speed override
JOG_JOINT_MAX_DEG_S = 45.0
JOG_TASK_LIN_MAX_MM_S = 80.0
JOG_TASK_ANG_MAX_DEG_S = 45.0
JOG_GRIP_MAX_DEG_S = 60.0
JOG_RAMP_S = 0.12
JOG_WATCHDOG_S = 0.22
CONTROL_DT = 0.01  # 100 Hz
HW_CMD_MIN_INTERVAL_S = 0.04  # 25 Hz throttle for Real HAL to prevent trajectory preemption ripple
HW_CMD_DURATION_S = 0.06  # 1.5x send interval for smooth interpolation


def detect_lan_ips() -> List[str]:
    ips: List[str] = []
    try:
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            sock.connect(("8.8.8.8", 80))
            ip = sock.getsockname()[0]
            if ip and not ip.startswith("127."):
                ips.append(ip)
        finally:
            sock.close()
    except OSError:
        pass
    try:
        for info in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET):
            ip = info[4][0]
            if ip and not ip.startswith("127.") and ip not in ips:
                ips.append(ip)
    except OSError:
        pass
    return ips


class PendantController:
    """Thread-safe controller managing OMX-F FSM, Jog, MoveJ/Task trajectories, and workcell storage."""

    def __init__(self, workcell_path: Path = WORKCELL_PATH, port: int = 8100, start_loop: bool = True) -> None:
        self.workcell_path = Path(workcell_path)
        self.port = int(port)
        self._lock = threading.RLock()
        self._cond = threading.Condition(self._lock)
        self._seq = 0
        self._stop_evt = threading.Event()

        self.workcell = self._load_workcell()

        home_pose = self.workcell["poses"].get("P1_Home", {"q_deg": [0.0, -45.0, 45.0, 90.0, 0.0], "grip_deg": 45.0})
        init_q = clamp_joints_deg(home_pose["q_deg"])
        init_grip = clamp(float(home_pose.get("grip_deg", 45.0)), *GRIPPER_LIMIT_DEG)

        # Digital I/O (Phase 3)
        _lab = (self.workcell.get("io") or {}).get("labels") or {}
        self.io = IOManager(_lab if (_lab.get("DI") or _lab.get("DO")) else None)

        # Vision (Phase 4) & LeRobot ACT Policy Bridge & One-Click Bringup
        self.vision = VisionManager(self.workcell["vision"], self._save_workcell, notify_cb=self._notify)
        self.policy = PolicyManager(notify_cb=self._notify)
        self.bringup = BringupManager(
            log_cb=self._log,
            notify_cb=self._notify,
            connect_real_cb=lambda: self.set_real_mode(True),
            disconnect_real_cb=lambda: self.set_real_mode(False),
        )

        # Dual hardware HAL
        self.virtual_hal = VirtualBackend(init_q, init_grip)
        self.real_hal = RealRosDockerBackend(on_feedback=self._on_real_feedback)
        self.active_mode = "Virtual"  # "Virtual" | "Real"
        self._last_hw_send_ts = 0.0

        # FSM & runtime parameters
        self.op_mode = "Manual"  # "Manual" | "Auto"
        self.servo_on = True
        self.estop = False
        self.safe_stop_msg = ""
        self.speed_override = 50  # 1..100
        self.q_deg: List[float] = list(init_q)
        self.grip_deg: float = float(init_grip)
        self.status_text = "대기 중"

        # Continuous Jog state
        self._jog_active = False
        self._jog_kind = "joint"  # "joint" | "task"
        self._jog_axis = 0
        self._jog_dir = 0.0
        self._jog_ref = "Base"
        self._jog_started_at = 0.0
        self._jog_last_beat = 0.0

        # Active PlannedTrajectory state (movej / movel)
        self._traj: Optional[PlannedTrajectory] = None
        self._traj_paused = False
        self._last_path_mm: List[List[float]] = []
        self._last_path_kind: str = ""

        # Phase 2 Program storage & execution engine
        self.programs_dir = PROGRAMS_DIR
        self.programs_dir.mkdir(parents=True, exist_ok=True)
        self.active_program: Dict[str, Any] = self._load_initial_program()
        self.runner = ProgramRunner(self)

        # Logs
        self._logs: Deque[Dict[str, str]] = deque(maxlen=120)
        self._log("OMX Dr.Dart-Platform 컨트롤러 초기화 완료 (Phase 2: movej/movel + 다중 제조사 IR)", "OK")

        # Digital Twin & Pen Drawing Studio bridge (twin_drawing/studio_api.py)
        self.twin_hub = TwinHubAdapter()
        self.studio = load_studio_manager(self.twin_hub, on_take_control=self._yield_control_to_studio) if start_loop else None
        self.twin_hub.update_from_pendant(self.q_deg, self.grip_deg)

        # Background 100 Hz control loop + 15 Hz ROS camera publisher (for ACT policy)
        self._thread: Optional[threading.Thread] = None
        self._cam_ros_thread: Optional[threading.Thread] = None
        if start_loop:
            self._thread = threading.Thread(target=self._control_loop, daemon=True)
            self._thread.start()
            self._cam_ros_thread = threading.Thread(target=self._camera_ros_loop, daemon=True)
            self._cam_ros_thread.start()

    # ---------------- Workcell persistence ----------------
    def _load_workcell(self) -> Dict[str, Any]:
        if self.workcell_path.is_file():
            try:
                loaded = json.loads(self.workcell_path.read_text(encoding="utf-8"))
                merged = copy.deepcopy(DEFAULT_WORKCELL)
                for key in ("poses", "tcps", "user_frames", "safety", "ui", "io", "vision"):
                    if isinstance(loaded.get(key), dict):
                        if key in ("safety", "ui", "io", "vision"):
                            merged[key].update(loaded[key])
                        else:
                            merged[key] = loaded[key]
                if loaded.get("active_tcp") in merged["tcps"]:
                    merged["active_tcp"] = loaded["active_tcp"]
                if loaded.get("active_user_frame") in merged["user_frames"]:
                    merged["active_user_frame"] = loaded["active_user_frame"]
                return merged
            except Exception:
                pass
        data = copy.deepcopy(DEFAULT_WORKCELL)
        self.workcell_path.parent.mkdir(parents=True, exist_ok=True)
        self.workcell_path.write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding="utf-8")
        return data

    def _save_workcell(self) -> None:
        self.workcell_path.parent.mkdir(parents=True, exist_ok=True)
        tmp = self.workcell_path.with_suffix(".tmp")
        tmp.write_text(json.dumps(self.workcell, ensure_ascii=False, indent=2), encoding="utf-8")
        tmp.replace(self.workcell_path)

    # ---------------- Helpers ----------------
    def _notify(self) -> None:
        with self._lock:
            self._seq += 1
            self._cond.notify_all()
            if hasattr(self, "twin_hub"):
                self.twin_hub.update_from_pendant(self.q_deg, self.grip_deg)

    def _log(self, msg: str, level: str = "INFO") -> None:
        ts = datetime.now().strftime("%H:%M:%S")
        with self._lock:
            self._logs.appendleft({"ts": ts, "level": level, "msg": msg})
            self._notify()

    def _active_tcp_xyz(self) -> List[float]:
        name = self.workcell["active_tcp"]
        tcp = self.workcell["tcps"].get(name) or {"xyz_mm": DEFAULT_TCP_GRIPPER_MM}
        return [float(v) for v in tcp["xyz_mm"]]

    def _active_user_frame(self) -> Dict[str, Any]:
        name = self.workcell["active_user_frame"]
        return self.workcell["user_frames"].get(name) or {"origin_mm": [0.0, 0.0, 0.0], "rpy_deg": [0.0, 0.0, 0.0]}

    def _floor_z_mm(self) -> float:
        return float(self.workcell["safety"].get("floor_z_mm", 5.0))

    def fsm_state(self) -> str:
        if self.estop:
            return "EMERGENCY_STOP"
        if self.safe_stop_msg:
            return "SAFE_STOP"
        if not self.servo_on:
            return "SAFE_OFF"
        if self._jog_active:
            return "TEACHING"
        if (self._traj is not None and not self._traj_paused) or self.runner.status in ("RUNNING", "STEPPING"):
            return "OPERATING"
        return "STANDBY"

    def _on_real_feedback(self, q_deg: List[float], grip_deg: float) -> None:
        with self._lock:
            if self.active_mode == "Real" and not self._jog_active and self._traj is None:
                self.q_deg = list(q_deg)
                self.grip_deg = float(grip_deg)
                self._notify()

    def _send_hw(
        self,
        q_deg: Sequence[float],
        grip_deg: float,
        duration_s: float = HW_CMD_DURATION_S,
        *,
        force: bool = True,
        now: Optional[float] = None,
    ) -> None:
        if self.active_mode == "Real":
            ts = time.monotonic() if now is None else now
            if not force and (ts - self._last_hw_send_ts) < HW_CMD_MIN_INTERVAL_S:
                return
            self._last_hw_send_ts = ts
            self.real_hal.send_command(q_deg, grip_deg, duration_s=duration_s)
        else:
            self.virtual_hal.send_command(q_deg, grip_deg, duration_s=duration_s)

    def _check_floor(self, next_q: Sequence[float], next_grip: float) -> Tuple[bool, float, float]:
        cur_low = lowest_point_mm(self.q_deg, self.grip_deg)
        nxt_low = lowest_point_mm(next_q, next_grip)
        floor = self._floor_z_mm()
        blocked = nxt_low < floor and nxt_low < cur_low - 1e-4
        return blocked, cur_low, nxt_low

    def _can_start_motion(self, allow_from_safe_stop: bool = False) -> Tuple[bool, str]:
        if self.estop:
            return False, "EMERGENCY_STOP 상태입니다. E-STOP 해제 후 조작하세요."
        if not self.servo_on:
            return False, "SERVO OFF (SAFE_OFF) 상태입니다. 하단 Servo를 On으로 켜세요."
        if self.safe_stop_msg and not allow_from_safe_stop:
            return False, f"SAFE_STOP 상태입니다: {self.safe_stop_msg}"
        return True, ""

    # ---------------- Snapshot / SSE ----------------
    def snapshot(self) -> Dict[str, Any]:
        with self._lock:
            tcp_xyz = self._active_tcp_xyz()
            uf = self._active_user_frame()
            _, posx_base = forward_kinematics(self.q_deg, tcp_xyz)
            posx_user = pose_in_frame(self.q_deg, tcp_xyz, "User", uf)
            low_z = lowest_point_mm(self.q_deg, self.grip_deg)
            poses_out: Dict[str, Any] = {}
            for pname, pdata in self.workcell["poses"].items():
                pq = list(pdata["q_deg"])
                _, p_fk = forward_kinematics(pq, tcp_xyz)
                poses_out[pname] = {
                    "q_deg": [round(v, 2) for v in pq],
                    "grip_deg": round(float(pdata.get("grip_deg", 45.0)), 1),
                    "comment": str(pdata.get("comment", "")),
                    "posx_base": [round(v, 2) for v in p_fk],
                }
            lan_ips = detect_lan_ips()
            return {
                "seq": self._seq,
                "fsm": self.fsm_state(),
                "op_mode": self.op_mode,
                "hw_mode": self.active_mode,
                "servo_on": self.servo_on,
                "estop": self.estop,
                "safe_stop_msg": self.safe_stop_msg,
                "speed_override": self.speed_override,
                "status_text": self.status_text,
                "q_deg": [round(v, 3) for v in self.q_deg],
                "grip_deg": round(self.grip_deg, 2),
                "posx_base": [round(v, 2) for v in posx_base],
                "posx_user": [round(v, 2) for v in posx_user],
                "lowest_z_mm": round(low_z, 2),
                "jogging": self._jog_active,
                "traj_active": self._traj is not None,
                "traj_paused": self._traj_paused,
                "traj_label": self._traj.label if self._traj else "",
                "traj_progress": round(self._traj.u, 3) if self._traj else 0.0,
                "active_path_mm": self._traj.path_mm if self._traj else self._last_path_mm,
                "active_path_kind": self._traj.kind if self._traj else self._last_path_kind,
                "active_tcp": self.workcell["active_tcp"],
                "tcps": self.workcell["tcps"],
                "active_user_frame": self.workcell["active_user_frame"],
                "user_frames": self.workcell["user_frames"],
                "safety": self.workcell["safety"],
                "ui": self.workcell["ui"],
                "poses": poses_out,
                "program_list": self.list_programs(),
                "active_program": self.active_program,
                "program_script": ir_to_script(self.active_program, self.workcell["ui"].get("vendor", "doosan"))[0],
                "program_line_map": ir_to_script(self.active_program, self.workcell["ui"].get("vendor", "doosan"))[1],
                "runner": self.runner.snapshot(),
                "io": self.io.snapshot(self.grip_deg),
                "vision": self.vision.snapshot(),
                "policy": self.policy.snapshot(),
                "bringup": self.bringup.snapshot(),
                "joint_limits": JOINT_LIMITS_DEG,
                "openrb_ports": find_openrb_ports(),
                "lan_urls": [f"http://{ip}:{self.port}" for ip in lan_ips] or [f"http://localhost:{self.port}"],
                "logs": list(self._logs)[:40],
            }

    def wait_for_update(self, last_seq: int, timeout: float = 1.0) -> Dict[str, Any]:
        with self._lock:
            self._cond.wait_for(lambda: self._seq != last_seq or self._stop_evt.is_set(), timeout=timeout)
        return self.snapshot()

    # ---------------- Power & Mode Controls ----------------
    def set_servo(self, on: bool) -> Tuple[bool, str]:
        with self._lock:
            if on and self.estop:
                return False, "E-STOP 해제 후 Servo를 켤 수 있습니다."
            self.servo_on = bool(on)
            if not self.servo_on:
                self._jog_active = False
                self.runner.stop()
                self._traj = None
                self._traj_paused = False
                self.status_text = "Servo Off (SAFE_OFF)"
                self._log("Servo Off → SAFE_OFF", "WARN")
            else:
                self.status_text = "Standby (Servo On)"
                self._log("Servo On → STANDBY", "OK")
            self._notify()
            return True, self.status_text

    def set_op_mode(self, mode: str) -> Tuple[bool, str]:
        if mode not in ("Manual", "Auto"):
            return False, "지원하지 않는 모드입니다."
        with self._lock:
            self.op_mode = mode
            self._log(f"운전 모드 전환: {mode}", "INFO")
            self._notify()
            return True, f"운전 모드: {mode}"

    def set_real_mode(self, real: bool) -> Tuple[bool, str]:
        if real:
            ok, msg = self.real_hal.connect(timeout_s=2.0)
            if not ok:
                with self._lock:
                    self._log(f"실물 모드 연결 실패: {msg}", "WARN")
                return False, msg
            fb = self.real_hal.get_state()
            with self._lock:
                self._jog_active = False
                self._traj = None
                self.active_mode = "Real"
                if fb:
                    self.q_deg, self.grip_deg = fb
                self.status_text = "실물 OMX-F 연결됨"
                self._log(msg, "OK")
                self._notify()
            return True, msg
        else:
            self.real_hal.disconnect()
            with self._lock:
                self._jog_active = False
                self._traj = None
                self.active_mode = "Virtual"
                self.virtual_hal.send_command(self.q_deg, self.grip_deg)
                self.status_text = "Virtual 시뮬레이터 모드"
                self._log("Virtual 시뮬레이션 모드로 전환", "INFO")
                self._notify()
            return True, "Virtual 모드로 전환됨"

    def trigger_estop(self) -> Tuple[bool, str]:
        with self._lock:
            self.estop = True
            self._jog_active = False
            self.runner.stop()
            self._traj = None
            self._traj_paused = False
            self._last_path_mm = []
            self._last_path_kind = ""
            is_real = self.active_mode == "Real"
            if is_real:
                # Sync to actual live hardware position BEFORE holding so we never snap/vibrate to a stale target
                fb = self.real_hal.get_state()
                if fb:
                    self.q_deg, self.grip_deg = fb
                self._send_hw(self.q_deg, self.grip_deg, duration_s=0.12)
            else:
                self._send_hw(self.q_deg, self.grip_deg, duration_s=0.05)
            self.status_text = "EMERGENCY_STOP 발동"
            self._log("EMERGENCY_STOP 발동 — 모든 모션/제어기 즉시 차단", "ERR")
            self._notify()

        # Run hardware/external stops outside lock & asynchronously so E-STOP reacts in <10ms
        self.policy.stop("E-STOP 발동", force_ros=is_real, async_ros=True)
        if self.studio is not None:
            try:
                self.studio.handle_estop({})
            except Exception:
                pass
        if is_real:
            threading.Thread(
                target=self.real_hal.set_arm_controller_active,
                args=(False,),
                daemon=True,
            ).start()
        return True, "EMERGENCY_STOP 발동"

    def reset_estop(self) -> Tuple[bool, str]:
        is_real = False
        with self._lock:
            self.estop = False
            self.safe_stop_msg = ""
            is_real = self.active_mode == "Real"
            if is_real:
                fb = self.real_hal.get_state()
                if fb:
                    self.q_deg, self.grip_deg = fb
            self.status_text = "E-STOP 해제됨 (대기)"
            self._log("EMERGENCY_STOP 해제 → STANDBY 복귀", "OK")
            self._notify()
        if is_real:
            threading.Thread(
                target=self.real_hal.set_arm_controller_active,
                args=(True,),
                daemon=True,
            ).start()
        return True, "E-STOP 해제 완료"

    def clear_safe_stop(self) -> Tuple[bool, str]:
        with self._lock:
            self.safe_stop_msg = ""
            self.status_text = "SAFE_STOP 해제됨"
            self._log("SAFE_STOP 해제 → STANDBY", "OK")
            self._notify()
            return True, "SAFE_STOP 해제 완료"

    def set_speed_override(self, pct: float) -> Tuple[bool, str]:
        with self._lock:
            val = int(round(clamp(float(pct), 1.0, 100.0)))
            self.speed_override = val
            self._notify()
            return True, f"속도 오버라이드: {val}%"

    def set_gripper(self, pos_deg: float) -> Tuple[bool, str]:
        with self._lock:
            ok, msg = self._can_start_motion(allow_from_safe_stop=True)
            if not ok:
                return False, msg
            target = clamp(float(pos_deg), *GRIPPER_LIMIT_DEG)
            self.grip_deg = target
            self._send_hw(self.q_deg, self.grip_deg, duration_s=0.25)
            label = "Grasp" if target < 20.0 else "Open"
            self._log(f"그리퍼 제어: {label} ({target:.1f}°)", "INFO")
            self._notify()
            return True, f"그리퍼 {target:.1f}°"

    def io_action(self, action: str, ch: Any = 1, val: Any = None, text: str = "", kind: str = "DO") -> Tuple[bool, str]:
        with self._lock:
            try:
                if action == "set_di":
                    self.io.set_di_sim(ch, val)
                    return self._io_done(f"[SIM] DI {int(ch)} = {'ON' if self.io.get_di(ch) else 'OFF'}")
                if action == "toggle_di":
                    self.io.set_di_sim(ch, 0 if self.io.get_di(ch) else 1)
                    return self._io_done(f"[SIM] DI {int(ch)} = {'ON' if self.io.get_di(ch) else 'OFF'}")
                if action == "set_do":
                    self.io.set_do(ch, val)
                    return self._io_done(f"DO {int(ch)} = {'ON' if self.io.get_do(ch) else 'OFF'}")
                if action == "toggle_do":
                    self.io.set_do(ch, 0 if self.io.get_do(ch) else 1)
                    return self._io_done(f"DO {int(ch)} = {'ON' if self.io.get_do(ch) else 'OFF'}")
                if action == "label":
                    ok, msg = self.io.set_label(kind, ch, text)
                    if ok:
                        self.workcell.setdefault("io", {})["labels"] = self.io.labels
                        self._save_workcell()
                        self._notify()
                    return ok, msg
                if action == "reset_outputs":
                    self.io.reset_outputs()
                    return self._io_done("모든 DO OFF")
            except ValueError as exc:
                return False, str(exc)
            return False, f"알 수 없는 I/O 동작: {action}"

    def _io_done(self, msg: str) -> Tuple[bool, str]:
        self._log(msg, "INFO")
        self._notify()
        return True, msg

    def read_backdrive_pose(self) -> Tuple[bool, str]:
        with self._lock:
            if self.active_mode == "Real":
                fb = self.real_hal.get_state()
                if fb:
                    self.q_deg, self.grip_deg = fb
                    self._log("실물 ROS /joint_states 현재 자세 동기화", "OK")
                    self._notify()
                    return True, "실물 현재 자세를 읽어왔습니다."
                return False, "실물 /joint_states 피드백이 없습니다."
        res, msg = read_direct_dxl_pose()
        if res is None:
            with self._lock:
                self._log(f"직접 교시 읽기 실패: {msg}", "WARN")
            return False, msg
        with self._lock:
            self.q_deg, self.grip_deg = res
            self.virtual_hal.send_command(self.q_deg, self.grip_deg)
            self._log(f"직접 교시 각도 읽기 완료: {[round(v,1) for v in self.q_deg]}", "OK")
            self._notify()
        return True, msg

    # ---------------- Jog Controls (Continuous + Watchdog + Step) ----------------
    def jog_start(self, kind: str, axis: int, direction: float, ref_frame: str = "Base") -> Tuple[bool, str]:
        with self._lock:
            # Allow upward recovery from floor SAFE_STOP
            ok, msg = self._can_start_motion(allow_from_safe_stop=True)
            if not ok:
                return False, msg
            d = 1.0 if float(direction) >= 0 else -1.0
            ax = int(axis)
            if kind == "joint" and not (0 <= ax <= 5):
                return False, "잘못된 관절 축 번호입니다."
            if kind == "task" and not (0 <= ax <= 4):
                return False, "잘못된 직교 축 번호입니다."
            self.runner.stop()
            self._traj = None
            self._traj_paused = False
            self._last_path_mm = []
            self._last_path_kind = ""
            self._jog_kind = kind
            self._jog_axis = ax
            self._jog_dir = d
            self._jog_ref = ref_frame or "Base"
            now = time.monotonic()
            self._jog_active = True
            self._jog_started_at = now
            self._jog_last_beat = now
            self.status_text = f"Jog {kind.upper()} axis {ax + 1} {'+' if d > 0 else '-'}"
            self._notify()
            return True, "Jog 시작"

    def jog_heartbeat(self) -> Tuple[bool, str]:
        with self._lock:
            if self._jog_active:
                self._jog_last_beat = time.monotonic()
            return True, "ok"

    def jog_stop(self, reason: str = "") -> Tuple[bool, str]:
        with self._lock:
            if self._jog_active:
                self._jog_active = False
                if reason:
                    self._log(reason, "WARN")
                self._send_hw(self.q_deg, self.grip_deg, duration_s=0.04)
                if not self.safe_stop_msg and not self.estop:
                    self.status_text = "대기 중"
                self._notify()
            return True, "Jog 정지"

    def jog_step(
        self,
        kind: str,
        axis: int,
        direction: float,
        step_val: float,
        ref_frame: str = "Base",
    ) -> Tuple[bool, str]:
        with self._lock:
            ok, msg = self._can_start_motion(allow_from_safe_stop=True)
            if not ok:
                return False, msg
            d = 1.0 if float(direction) >= 0 else -1.0
            ax = int(axis)
            step = max(0.05, float(step_val))
            next_q = list(self.q_deg)
            next_grip = self.grip_deg

            if kind == "joint":
                if ax == 5:
                    next_grip = clamp(self.grip_deg + d * step, *GRIPPER_LIMIT_DEG)
                elif 0 <= ax < 5:
                    lo, hi = JOINT_LIMITS_DEG[ax]
                    next_q[ax] = clamp(self.q_deg[ax] + d * step, lo, hi)
                else:
                    return False, "잘못된 관절 축"
            elif kind == "task":
                if not (0 <= ax < 5):
                    return False, "잘못된 직교 축"
                delta = [0.0] * 5
                delta[ax] = d * step
                target = apply_task_delta(
                    self.q_deg,
                    delta,
                    ref_frame=ref_frame,
                    tcp_xyz_mm=self._active_tcp_xyz(),
                    user_frame=self._active_user_frame(),
                )
                sol, err = inverse_kinematics(target, tcp_xyz_mm=self._active_tcp_xyz(), seed_q_deg=self.q_deg)
                if sol is None:
                    self._log(f"Task Jog 실패 ({ref_frame}): {err}", "WARN")
                    return False, err
                next_q = sol
            else:
                return False, "잘못된 Jog 타입"

            blocked, _, nxt_low = self._check_floor(next_q, next_grip)
            if blocked:
                self.safe_stop_msg = f"바닥 안전 한계 도달 ({nxt_low:.1f} mm < {self._floor_z_mm():.1f} mm)"
                self.status_text = "SAFE_STOP (바닥 보호)"
                self._log(f"SAFE_STOP: {self.safe_stop_msg}", "WARN")
                self._notify()
                return False, self.safe_stop_msg

            # Moving safely clears floor SAFE_STOP automatically
            if self.safe_stop_msg:
                self.safe_stop_msg = ""

            self.q_deg = next_q
            self.grip_deg = next_grip
            self._send_hw(self.q_deg, self.grip_deg, duration_s=0.12)
            label = (["J1", "J2", "J3", "J4", "J5", "Grip"][ax] if kind == "joint" else ["X", "Y", "Z", "Pitch", "Roll"][ax])
            self.status_text = f"Step {label} {'+' if d > 0 else '-'}{step:.2f}"
            self._notify()
            return True, self.status_text

    # ---------------- Planned Motion (`movej` & `movel`) ----------------
    def start_movej(
        self,
        target_q_deg: Sequence[float],
        grip_deg: Optional[float] = None,
        vel_deg_s: float = 60.0,
        acc_deg_s2: float = 120.0,
        blend_r_mm: float = 0.0,
        time_s: float = 0.0,
        label: str = "MoveJ",
    ) -> Tuple[bool, str]:
        with self._lock:
            ok, msg = self._can_start_motion(allow_from_safe_stop=True)
            if not ok:
                return False, msg
            traj, err = plan_movej(
                self.q_deg,
                self.grip_deg,
                target_q_deg,
                grip_goal=grip_deg,
                vel_deg_s=vel_deg_s,
                acc_deg_s2=acc_deg_s2,
                tcp_xyz_mm=self._active_tcp_xyz(),
                floor_z_mm=self._floor_z_mm(),
                max_vel_limit=float(self.workcell["safety"].get("max_joint_vel_deg_s", 60.0)),
                time_s=time_s,
                blend_r_mm=blend_r_mm,
                label=label,
            )
            if traj is None:
                self._log(f"MoveJ 계획 실패: {err}", "WARN")
                return False, err
            self._jog_active = False
            self._traj_paused = False
            self.safe_stop_msg = ""
            self._traj = traj
            self._last_path_mm = list(traj.path_mm)
            self._last_path_kind = traj.kind
            self.status_text = f"이동 중 → {label}"
            self._log(f"MoveJ 시작 → {label} ({traj.duration_s:.2f}s)", "INFO")
            self._notify()
            return True, f"{label} 이동 시작"

    def start_movel(
        self,
        target_posx: Sequence[float],
        ref_frame: str = "Base",
        mod: str = "ABS",
        grip_deg: Optional[float] = None,
        vel_mm_s: float = 50.0,
        acc_mm_s2: float = 100.0,
        blend_r_mm: float = 0.0,
        time_s: float = 0.0,
        label: str = "MoveL",
    ) -> Tuple[bool, str]:
        with self._lock:
            ok, msg = self._can_start_motion(allow_from_safe_stop=True)
            if not ok:
                return False, msg
            tcp = self._active_tcp_xyz()
            uf = self._active_user_frame()
            fname = (ref_frame or "Base").replace("DR_", "").capitalize()
            m = str(mod or "ABS").upper()
            vals = [float(v) for v in target_posx[:5]]

            if m == "REL":
                target_base = apply_task_delta(self.q_deg, vals, ref_frame=fname, tcp_xyz_mm=tcp, user_frame=uf)
            elif fname == "User":
                t_bu = user_frame_matrix(uf["origin_mm"], uf["rpy_deg"])
                pb = mat4_transform_pt(t_bu, [vals[0] * 0.001, vals[1] * 0.001, vals[2] * 0.001])
                target_base = [
                    pb[0] * 1000.0,
                    pb[1] * 1000.0,
                    pb[2] * 1000.0,
                    vals[3] + float(uf["rpy_deg"][1]),
                    vals[4] + float(uf["rpy_deg"][0]),
                ]
            else:
                target_base = vals

            traj, err = plan_movel(
                self.q_deg,
                self.grip_deg,
                target_base,
                grip_goal=grip_deg,
                vel_mm_s=vel_mm_s,
                acc_mm_s2=acc_mm_s2,
                tcp_xyz_mm=tcp,
                floor_z_mm=self._floor_z_mm(),
                max_vel_limit=float(self.workcell["safety"].get("max_joint_vel_deg_s", 60.0)),
                time_s=time_s,
                blend_r_mm=blend_r_mm,
                label=label,
            )
            if traj is None:
                self._log(f"MoveL 계획 실패: {err}", "WARN")
                return False, err
            self._jog_active = False
            self._traj_paused = False
            self.safe_stop_msg = ""
            self._traj = traj
            self._last_path_mm = list(traj.path_mm)
            self._last_path_kind = traj.kind
            self.status_text = f"직선 이동 → {label}"
            self._log(f"MoveL 시작 → {label} ({traj.duration_s:.2f}s, {len(traj.q_knots)}점)", "INFO")
            self._notify()
            return True, f"{label} 직선 이동 시작"

    def move_to_joint_pose(
        self,
        target_q_deg: Sequence[float],
        grip_deg: Optional[float] = None,
        label: str = "MoveJ",
    ) -> Tuple[bool, str]:
        return self.start_movej(target_q_deg, grip_deg=grip_deg, label=label)

    def move_to_pose_name(self, name: str, mode: str = "movej", vel: Optional[float] = None, acc: Optional[float] = None) -> Tuple[bool, str]:
        with self._lock:
            pdata = self.workcell["poses"].get(name)
            if not pdata:
                return False, f"포즈 '{name}'를 찾을 수 없습니다."
            if str(mode).lower() == "movel":
                _, px = forward_kinematics(pdata["q_deg"], self._active_tcp_xyz())
                return self.start_movel(
                    px,
                    ref_frame="Base",
                    mod="ABS",
                    grip_deg=pdata.get("grip_deg"),
                    vel_mm_s=float(vel) if vel is not None else 50.0,
                    acc_mm_s2=float(acc) if acc is not None else 100.0,
                    label=f"MoveL {name}",
                )
            return self.start_movej(
                pdata["q_deg"],
                grip_deg=pdata.get("grip_deg"),
                vel_deg_s=float(vel) if vel is not None else 60.0,
                acc_deg_s2=float(acc) if acc is not None else 120.0,
                label=name,
            )

    def move_to_task_pose(self, posx: Sequence[float], ref_frame: str = "Base", label: str = "MoveTask", mode: str = "movel", mod: str = "ABS", vel: Optional[float] = None, acc: Optional[float] = None) -> Tuple[bool, str]:
        if str(mode).lower() == "movel":
            return self.start_movel(
                posx,
                ref_frame=ref_frame,
                mod=mod,
                vel_mm_s=float(vel) if vel is not None else 50.0,
                acc_mm_s2=float(acc) if acc is not None else 100.0,
                label=label,
            )
        with self._lock:
            tcp = self._active_tcp_xyz()
            uf = self._active_user_frame()
            if str(mod).upper() == "REL":
                target_base = apply_task_delta(self.q_deg, posx, ref_frame=ref_frame, tcp_xyz_mm=tcp, user_frame=uf)
            else:
                target_base = [float(v) for v in posx[:5]]
                if (ref_frame or "Base").replace("DR_", "").capitalize() == "User":
                    t_bu = user_frame_matrix(uf["origin_mm"], uf["rpy_deg"])
                    pb = mat4_transform_pt(t_bu, [target_base[0] * 0.001, target_base[1] * 0.001, target_base[2] * 0.001])
                    target_base = [pb[0] * 1000.0, pb[1] * 1000.0, pb[2] * 1000.0, target_base[3] + float(uf["rpy_deg"][1]), target_base[4] + float(uf["rpy_deg"][0])]
            sol, err = inverse_kinematics(target_base, tcp_xyz_mm=tcp, seed_q_deg=self.q_deg)
            if sol is None:
                return False, err
            return self.start_movej(sol, label=label)

    # ---------------- Program Storage & Execution API ----------------
    def _load_initial_program(self) -> Dict[str, Any]:
        for preferred in ("Task_MoveL_Square.json", "Task_PickPlace_Demo.json"):
            p = self.programs_dir / preferred
            if p.is_file():
                try:
                    return json.loads(p.read_text(encoding="utf-8"))
                except Exception:
                    pass
        files = sorted(self.programs_dir.glob("*.json"))
        if files:
            try:
                return json.loads(files[0].read_text(encoding="utf-8"))
            except Exception:
                pass
        return {"name": "Task_Untitled", "description": "", "commands": []}

    def list_programs(self) -> List[str]:
        return sorted(p.stem for p in self.programs_dir.glob("*.json"))

    def load_program(self, name: str) -> Tuple[bool, str]:
        clean = Path(str(name)).name.replace(".json", "").strip()
        p = self.programs_dir / f"{clean}.json"
        if not p.is_file():
            return False, f"프로그램 '{clean}'을 찾을 수 없습니다."
        try:
            data = json.loads(p.read_text(encoding="utf-8"))
        except Exception as exc:
            return False, f"프로그램 로드 오류: {exc}"
        with self._lock:
            self.runner.stop()
            self.active_program = data
            self._log(f"프로그램 로드: {clean}", "INFO")
            self._notify()
        return True, f"'{clean}' 로드됨"

    def save_program(self, program: Dict[str, Any]) -> Tuple[bool, str]:
        raw_name = str(program.get("name", "")).strip() or "Task_Untitled"
        clean = "".join(c for c in raw_name if c.isalnum() or c in ("_", "-")) or "Task_Untitled"
        data = {
            "name": clean,
            "description": str(program.get("description", "")),
            "commands": list(program.get("commands", [])),
        }
        p = self.programs_dir / f"{clean}.json"
        with self._lock:
            tmp = p.with_suffix(".tmp")
            tmp.write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding="utf-8")
            tmp.replace(p)
            self.active_program = data
            self._log(f"프로그램 저장: {clean} ({len(data['commands'])}줄)", "OK")
            self._notify()
        return True, f"'{clean}' 저장 완료"

    def delete_program(self, name: str) -> Tuple[bool, str]:
        clean = Path(str(name)).name.replace(".json", "").strip()
        p = self.programs_dir / f"{clean}.json"
        if not p.is_file():
            return False, f"프로그램 '{clean}' 없음"
        with self._lock:
            if len(self.list_programs()) <= 1:
                return False, "최소 1개 프로그램은 유지해야 합니다."
            self.runner.stop()
            p.unlink()
            if self.active_program.get("name") == clean:
                self.active_program = self._load_initial_program()
            self._log(f"프로그램 삭제: {clean}", "WARN")
            self._notify()
        return True, f"'{clean}' 삭제됨"

    def compile_program_script(self, script_text: str, vendor: Optional[str] = None) -> Tuple[bool, str]:
        v = vendor or self.workcell["ui"].get("vendor", "doosan")
        parsed, err = script_to_ir(script_text, vendor=v, existing_program=self.active_program)
        if parsed is None:
            return False, err
        with self._lock:
            self.runner.stop()
            self.active_program = parsed
            self._log(f"스크립트({v}) → IR 반영 완료 ({len(parsed['commands'])}줄)", "OK")
            self._notify()
        return True, f"트리에 반영됨 ({len(parsed['commands'])}줄)"

    def export_program_script(self, vendor: Optional[str] = None) -> Tuple[str, Dict[int, int]]:
        with self._lock:
            v = vendor or self.workcell["ui"].get("vendor", "doosan")
            return ir_to_script(self.active_program, vendor=v)

    def align_action(self, mode: str) -> Tuple[bool, str]:
        with self._lock:
            tcp = self._active_tcp_xyz()
            _, cur = forward_kinematics(self.q_deg, tcp)
            if mode == "vertical":
                sol, err = inverse_kinematics([cur[0], cur[1], cur[2], 90.0, cur[4]], tcp, self.q_deg)
                return self.move_to_joint_pose(sol, label="Align 수직(90°)") if sol else (False, err)
            if mode == "horizontal":
                sol, err = inverse_kinematics([cur[0], cur[1], cur[2], 0.0, cur[4]], tcp, self.q_deg)
                return self.move_to_joint_pose(sol, label="Align 수평(0°)") if sol else (False, err)
            if mode == "roll_zero":
                nq = list(self.q_deg)
                nq[4] = 0.0
                return self.move_to_joint_pose(nq, label="Roll 0° 정렬")
            if mode == "home":
                return self.move_to_pose_name("P1_Home")
            if mode == "zero":
                return self.move_to_pose_name("P2_Zero")
            return False, "알 수 없는 Align 명령"

    def halt_motion(self, action: str) -> Tuple[bool, str]:
        with self._lock:
            if action == "pause":
                if self.runner.status in ("RUNNING", "STEPPING"):
                    self.runner.pause()
                if self._traj is not None:
                    self._traj_paused = True
                    self.status_text = f"일시정지 ({self._traj.label})"
                    self._log(f"일시정지: {self._traj.label}", "WARN")
                self._jog_active = False
            elif action == "resume":
                if self.runner.status == "PAUSED":
                    self.runner.start()
                elif self._traj is not None and not self.estop and self.servo_on:
                    self._traj_paused = False
                    self.status_text = f"재개 → {self._traj.label}"
                    self._log(f"재개: {self._traj.label}", "INFO")
            elif action == "stop":
                self._jog_active = False
                self.runner.stop()
                self._traj = None
                self._traj_paused = False
                self._last_path_mm = []
                self._last_path_kind = ""
                self.status_text = "정지됨"
                self._send_hw(self.q_deg, self.grip_deg, duration_s=0.05)
                self._log("모션/프로그램 정지", "INFO")
            else:
                return False, "알 수 없는 정지 명령"
            self._notify()
            return True, self.status_text

    # ---------------- Global Poses & Workcell CRUD ----------------
    def save_pose(
        self,
        name: str,
        q_deg: Optional[Sequence[float]] = None,
        grip_deg: Optional[float] = None,
        comment: str = "",
    ) -> Tuple[bool, str]:
        clean = str(name).strip()
        if not clean:
            return False, "포즈 이름을 입력하세요."
        with self._lock:
            pq = clamp_joints_deg(q_deg if q_deg is not None else self.q_deg)
            pg = clamp(float(grip_deg if grip_deg is not None else self.grip_deg), *GRIPPER_LIMIT_DEG)
            self.workcell["poses"][clean] = {
                "q_deg": [round(v, 2) for v in pq],
                "grip_deg": round(pg, 1),
                "comment": str(comment).strip(),
            }
            self._save_workcell()
            self._log(f"Global Pose 저장: {clean}", "OK")
            self._notify()
            return True, f"포즈 '{clean}' 저장됨"

    def delete_pose(self, name: str) -> Tuple[bool, str]:
        with self._lock:
            if name not in self.workcell["poses"]:
                return False, f"포즈 '{name}'가 없습니다."
            if len(self.workcell["poses"]) <= 1:
                return False, "최소 1개의 포즈는 남겨두어야 합니다."
            del self.workcell["poses"][name]
            self._save_workcell()
            self._log(f"Global Pose 삭제: {name}", "WARN")
            self._notify()
            return True, f"포즈 '{name}' 삭제됨"

    def rename_pose(self, old_name: str, new_name: str) -> Tuple[bool, str]:
        new_clean = str(new_name).strip()
        if not new_clean:
            return False, "새 이름을 입력하세요."
        with self._lock:
            if old_name not in self.workcell["poses"]:
                return False, f"포즈 '{old_name}'가 없습니다."
            if new_clean in self.workcell["poses"] and new_clean != old_name:
                return False, f"이미 '{new_clean}' 포즈가 존재합니다."
            self.workcell["poses"][new_clean] = self.workcell["poses"].pop(old_name)
            self._save_workcell()
            self._log(f"Global Pose 이름 변경: {old_name} → {new_clean}", "INFO")
            self._notify()
            return True, f"이름 변경 완료: {new_clean}"

    def set_active_tcp(self, name: str) -> Tuple[bool, str]:
        with self._lock:
            if name not in self.workcell["tcps"]:
                return False, f"TCP '{name}'가 없습니다."
            self.workcell["active_tcp"] = name
            self._save_workcell()
            self._log(f"활성 TCP 변경: {name}", "OK")
            self._notify()
            return True, f"활성 TCP: {name}"

    def save_tcp(self, name: str, xyz_mm: Sequence[float], rpy_deg: Optional[Sequence[float]] = None) -> Tuple[bool, str]:
        clean = str(name).strip()
        if not clean:
            return False, "TCP 이름을 입력하세요."
        with self._lock:
            self.workcell["tcps"][clean] = {
                "xyz_mm": [round(float(v), 2) for v in xyz_mm[:3]],
                "rpy_deg": [round(float(v), 2) for v in (rpy_deg or [0.0, 0.0, 0.0])[:3]],
            }
            self.workcell["active_tcp"] = clean
            self._save_workcell()
            self._log(f"TCP 저장 및 활성화: {clean} {xyz_mm[:3]}", "OK")
            self._notify()
            return True, f"TCP '{clean}' 저장됨"

    def set_user_frame(self, name: str, origin_mm: Sequence[float], rpy_deg: Sequence[float]) -> Tuple[bool, str]:
        clean = str(name).strip() or self.workcell["active_user_frame"]
        with self._lock:
            self.workcell["user_frames"][clean] = {
                "origin_mm": [round(float(v), 2) for v in origin_mm[:3]],
                "rpy_deg": [round(float(v), 2) for v in rpy_deg[:3]],
            }
            self.workcell["active_user_frame"] = clean
            self._save_workcell()
            self._log(f"User 좌표계 갱신: {clean} origin={origin_mm[:3]}", "OK")
            self._notify()
            return True, f"User 좌표계 '{clean}' 저장됨"

    def teach_user_origin_from_current(self) -> Tuple[bool, str]:
        with self._lock:
            _, cur = forward_kinematics(self.q_deg, self._active_tcp_xyz())
            name = self.workcell["active_user_frame"]
            rpy = self.workcell["user_frames"][name].get("rpy_deg", [0.0, 0.0, 0.0])
            origin = [round(cur[0], 2), round(cur[1], 2), round(cur[2], 2)]
            self.workcell["user_frames"][name] = {"origin_mm": origin, "rpy_deg": rpy}
            self._save_workcell()
            self._log(f"현재 TCP를 User 원점으로 티칭: {origin} mm", "OK")
            self._notify()
            return True, f"User 원점 갱신: {origin}"

    def update_safety(self, updates: Dict[str, Any]) -> Tuple[bool, str]:
        with self._lock:
            if "floor_z_mm" in updates:
                self.workcell["safety"]["floor_z_mm"] = round(clamp(float(updates["floor_z_mm"]), -50.0, 150.0), 1)
            if "max_joint_vel_deg_s" in updates:
                self.workcell["safety"]["max_joint_vel_deg_s"] = round(clamp(float(updates["max_joint_vel_deg_s"]), 5.0, 120.0), 1)
            if "require_3pe" in updates:
                self.workcell["safety"]["require_3pe"] = bool(updates["require_3pe"])
            if "vendor" in updates and updates["vendor"] in SUPPORTED_VENDORS:
                self.workcell["ui"]["vendor"] = updates["vendor"]
            self._save_workcell()
            self._log("워크셀 안전/설정 업데이트됨", "INFO")
            self._notify()
            return True, "설정 저장 완료"

    def clear_logs(self) -> None:
        with self._lock:
            self._logs.clear()
            self._notify()

    # ---------------- 100 Hz Real-Time Control Loop ----------------
    def _camera_ros_loop(self) -> None:
        """Stream live camera JPEG frames to /camera1/image_raw/compressed (~15 Hz) in Real mode."""
        while not self._stop_evt.is_set():
            if self.active_mode == "Real" and self.real_hal.is_connected():
                try:
                    jpg = self.vision.frame_jpeg(quality=65)
                    if jpg:
                        self.real_hal.send_camera_jpeg(jpg)
                except Exception:
                    pass
                time.sleep(0.066)
            else:
                time.sleep(0.25)

    def _control_loop(self) -> None:
        prev = time.monotonic()
        while not self._stop_evt.is_set():
            now = time.monotonic()
            dt = min(0.04, max(0.001, now - prev))
            prev = now
            self.step(dt, now=now)
            sleep_for = CONTROL_DT - (time.monotonic() - now)
            if sleep_for > 0:
                time.sleep(sleep_for)

    def step(self, dt: float, now: Optional[float] = None) -> None:
        """Single control tick (exposed for deterministic unit tests)."""
        ts = time.monotonic() if now is None else now
        with self._lock:
            if self.estop or not self.servo_on:
                return

            # 1. Continuous Jog with Watchdog & velocity ramp
            if self._jog_active:
                if ts - self._jog_last_beat > JOG_WATCHDOG_S:
                    self._jog_active = False
                    self._send_hw(self.q_deg, self.grip_deg, duration_s=0.04)
                    self.status_text = "Watchdog 정지"
                    self._log("Watchdog: 터치 해제 또는 통신 지연으로 Jog 자동 정지", "WARN")
                    self._notify()
                    return

                ramp = clamp((ts - self._jog_started_at) / JOG_RAMP_S, 0.15, 1.0)
                ov = self.speed_override / 100.0
                next_q = list(self.q_deg)
                next_grip = self.grip_deg

                if self._jog_kind == "joint":
                    if self._jog_axis == 5:
                        next_grip = clamp(
                            self.grip_deg + self._jog_dir * JOG_GRIP_MAX_DEG_S * ov * ramp * dt,
                            *GRIPPER_LIMIT_DEG,
                        )
                    else:
                        lo, hi = JOINT_LIMITS_DEG[self._jog_axis]
                        next_q[self._jog_axis] = clamp(
                            self.q_deg[self._jog_axis] + self._jog_dir * JOG_JOINT_MAX_DEG_S * ov * ramp * dt,
                            lo,
                            hi,
                        )
                else:
                    rate = JOG_TASK_LIN_MAX_MM_S if self._jog_axis <= 2 else JOG_TASK_ANG_MAX_DEG_S
                    delta = [0.0] * 5
                    delta[self._jog_axis] = self._jog_dir * rate * ov * ramp * dt
                    target = apply_task_delta(
                        self.q_deg,
                        delta,
                        ref_frame=self._jog_ref,
                        tcp_xyz_mm=self._active_tcp_xyz(),
                        user_frame=self._active_user_frame(),
                    )
                    sol, err = inverse_kinematics(target, self._active_tcp_xyz(), self.q_deg)
                    if sol is None:
                        self._jog_active = False
                        self.status_text = f"Jog 한계 도달 ({err})"
                        self._log(f"Jog 중단: {err}", "WARN")
                        self._notify()
                        return
                    next_q = sol

                blocked, _, nxt_low = self._check_floor(next_q, next_grip)
                if blocked:
                    self._jog_active = False
                    self.safe_stop_msg = f"바닥 안전 한계 도달 ({nxt_low:.1f} mm < {self._floor_z_mm():.1f} mm)"
                    self.status_text = "SAFE_STOP (바닥 보호)"
                    self._log(f"SAFE_STOP: {self.safe_stop_msg}", "WARN")
                    self._notify()
                    return

                if self.safe_stop_msg:
                    self.safe_stop_msg = ""
                self.q_deg = next_q
                self.grip_deg = next_grip
                self._send_hw(self.q_deg, self.grip_deg, duration_s=HW_CMD_DURATION_S, force=False, now=ts)
                self._notify()
                return

            # 2. Sampled Quintic S-Curve Trajectory (`movej` / `movel`)
            if self._traj is not None and not self._traj_paused:
                tr = self._traj
                ov = max(0.05, self.speed_override / 100.0)
                tr.u = min(1.0, tr.u + (dt / tr.duration_s) * ov)
                next_q, next_grip = tr.eval_at(tr.u)

                blocked, _, nxt_low = self._check_floor(next_q, next_grip)
                if blocked:
                    self._traj = None
                    self._traj_paused = False
                    self.safe_stop_msg = f"이동 중 바닥 안전 한계 도달 ({nxt_low:.1f} mm)"
                    self.status_text = "SAFE_STOP (바닥 보호)"
                    self._log(f"SAFE_STOP: {self.safe_stop_msg}", "WARN")
                    self.runner.stop(self.safe_stop_msg)
                    self._notify()
                    return

                self.q_deg = next_q
                self.grip_deg = next_grip
                is_done = tr.u >= 1.0
                self._send_hw(self.q_deg, self.grip_deg, duration_s=HW_CMD_DURATION_S, force=is_done, now=ts)
                if is_done:
                    lbl = tr.label
                    self._traj = None
                    self._traj_paused = False
                    self.status_text = f"이동 완료 → {lbl}"
                    self._log(f"이동 완료: {lbl}", "OK")
                self._notify()

            # 3. Advance Phase 2 Program Runner & ACT Policy timer
            self.policy.tick(dt)
            self.runner.tick(dt)

    def vision_action(self, action: str, body: Dict[str, Any]) -> Tuple[bool, str, Optional[Dict[str, Any]]]:
        v = self.vision
        extra: Optional[Dict[str, Any]] = None
        if action == "inspect":
            ok, msg, extra = v.inspect(str(body.get("job", "job_top")))
            if ok:
                self._log(f"[Vision] {body.get('job', 'job_top')} → {msg}", "OK" if msg == "PASS" else "WARN")
        elif action == "calibrate":
            ok, msg = v.set_calibration(body.get("src", []), body.get("dst", []))
        elif action == "clear_calibration":
            ok, msg = v.clear_calibration()
        elif action == "save_job":
            ok, msg = v.save_job(str(body.get("name", "")), body.get("job", {}))
        elif action == "set_source":
            ok, msg = v.set_source(body.get("role"), body.get("source"))
        elif action == "virtual":
            ok, msg = v.virtual_action(str(body.get("op", "")), body)
        elif action == "capture_dataset":
            ok, msg, extra = v.capture_dataset(str(body.get("tag", "sample")))
            if ok:
                self._log(f"[Dataset] {msg}", "OK")
        elif action == "vlm_ask":
            ok, msg, extra = v.vlm_ask(
                str(body.get("prompt", "")),
                str(body.get("model", "")),
                temperature=float(body.get("temperature", 0.0)),
                max_side=int(body.get("max_side", 640)),
            )
            if ok:
                self._log(f"[VLM] {msg}", "OK")
        elif action == "vlm_refresh":
            st = v.vlm.status(force=True)
            ok = bool(st.get("online"))
            msg = f"Ollama 연결됨 ({len(st.get('models', []))}개 모델)" if ok else (st.get("error") or "Ollama 오프라인")
            extra = st
        elif action == "vlm_start_server":
            ok, msg = v.vlm.start_server()
            extra = v.vlm.status(force=True)
            if ok:
                self._log(f"[VLM] {msg}", "OK")
        elif action == "vlm_pick_place":
            ok, msg, extra = self.start_vlm_pick_place(body)
        elif action == "vlm_stop":
            self.runner.stop()
            ok, msg = True, "VLM Pick & Place 정지"
        elif action == "set_cam_ctrl":
            ok, msg = v.set_camera_control(str(body.get("key", "")), body.get("value", 0))
        elif action == "reset_cam_ctrl":
            ok, msg = v.reset_camera_controls()
        elif action == "current_tcp":
            with self._lock:
                _, px = forward_kinematics(self.q_deg, self._active_tcp_xyz())
            return True, "현재 TCP", {"x": round(px[0], 1), "y": round(px[1], 1), "z": round(px[2], 1)}
        else:
            return False, f"알 수 없는 비전 동작: {action}", None
        self._notify()
        return ok, msg, extra

    def start_vlm_pick_place(self, body: Dict[str, Any]) -> Tuple[bool, str, Optional[Dict[str, Any]]]:
        """Run VLM (+CV refinement) Pick & Place safely through ProgramRunner."""
        v = self.vision
        place_key = str(body.get("place", "P1_Home")).strip() or "P1_Home"
        use_last = bool(body.get("use_last", False))
        ignore_fail = bool(body.get("ignore_fail", False))
        prompt = str(body.get("prompt", "")).strip()
        model = str(body.get("model", "")).strip()

        res: Optional[Dict[str, Any]] = None
        if use_last and v.last_result and v.last_result.get("posx"):
            res = dict(v.last_result)
        else:
            job_patch: Dict[str, Any] = {"detector": "vlm"}
            if prompt:
                job_patch["prompt"] = prompt
            if model:
                job_patch["vlm_model"] = model
            if "cv_refine" in body:
                job_patch["cv_refine"] = bool(body["cv_refine"])
            if "temperature" in body:
                job_patch["temperature"] = float(body["temperature"])
            if "max_side" in body:
                job_patch["max_side"] = int(body["max_side"])
            v.save_job("job_vlm", job_patch)
            ok, msg, res = v.inspect("job_vlm")
            if not ok or not res:
                return False, msg, None

        if res.get("count", 0) <= 0 or not res.get("posx") or not res.get("posx_above"):
            return False, "파지할 대상 또는 로봇 좌표가 없습니다. 먼저 캘리브레이션과 VLM 검사를 확인하세요.", res
        if not res.get("passed") and not ignore_fail:
            return False, "FAIL 판정 부품입니다 (불량 부품은 파지하지 않음). 강제 파지가 필요하면 양품 조건을 확인하세요.", res

        can_ok, can_msg = self._can_start_motion(allow_from_safe_stop=False)
        if not can_ok:
            return False, f"로봇 모션 시작 불가: {can_msg}", res

        posx = [round(float(x), 1) for x in res["posx"]]
        posx_above = [round(float(x), 1) for x in res["posx_above"]]

        # Pre-check IK reachability for pick poses
        with self._lock:
            tcp = self._active_tcp_xyz()
            seed = list(self.q_deg)
        sol_up, err_up = inverse_kinematics(posx_above, tcp_xyz_mm=tcp, seed_q_deg=seed)
        if sol_up is None:
            return False, f"접근 위치 도달 불가 {posx_above}: {err_up}", res
        sol_dn, err_dn = inverse_kinematics(posx, tcp_xyz_mm=tcp, seed_q_deg=sol_up)
        if sol_dn is None:
            return False, f"파지 위치 도달 불가 {posx}: {err_dn}", res

        # Place target zones (inside OMX-F top-down reach)
        place_zones: Dict[str, List[float]] = {
            "right_zone": [180.0, -100.0, 15.0, 90.0, 0.0],
            "left_zone": [180.0, 100.0, 15.0, 90.0, 0.0],
            "front_zone": [225.0, 0.0, 15.0, 90.0, 0.0],
        }
        cmds: List[Dict[str, Any]] = [
            {"id": 1, "type": "GRIPPER", "indent": 0, "suppressed": False, "params": {"action": "release", "pos_deg": 45}},
            {"id": 2, "type": "MOVE_L", "indent": 0, "suppressed": False,
             "params": {"target_mode": "expr", "expr": str(posx_above), "vel": 60, "acc": 100, "r": 0, "ref": "Base", "mod": "ABS"}},
            {"id": 3, "type": "MOVE_L", "indent": 0, "suppressed": False,
             "params": {"target_mode": "expr", "expr": str(posx), "vel": 45, "acc": 80, "r": 0, "ref": "Base", "mod": "ABS"}},
            {"id": 4, "type": "GRIPPER", "indent": 0, "suppressed": False, "params": {"action": "grasp", "pos_deg": 8}},
            {"id": 5, "type": "MOVE_L", "indent": 0, "suppressed": False,
             "params": {"target_mode": "expr", "expr": str(posx_above), "vel": 60, "acc": 100, "r": 0, "ref": "Base", "mod": "ABS"}},
        ]
        if place_key in place_zones:
            p_dn = list(place_zones[place_key])
            p_up = [p_dn[0], p_dn[1], round(p_dn[2] + 40.0, 1), p_dn[3], p_dn[4]]
            sol_pu, err_pu = inverse_kinematics(p_up, tcp_xyz_mm=tcp, seed_q_deg=sol_up)
            if sol_pu is None:
                return False, f"Place 접근 위치 도달 불가 {p_up}: {err_pu}", res
            sol_pd, err_pd = inverse_kinematics(p_dn, tcp_xyz_mm=tcp, seed_q_deg=sol_pu)
            if sol_pd is None:
                return False, f"Place 위치 도달 불가 {p_dn}: {err_pd}", res
            cmds.extend([
                {"id": 6, "type": "MOVE_L", "indent": 0, "suppressed": False,
                 "params": {"target_mode": "expr", "expr": str(p_up), "vel": 60, "acc": 100, "r": 0, "ref": "Base", "mod": "ABS"}},
                {"id": 7, "type": "MOVE_L", "indent": 0, "suppressed": False,
                 "params": {"target_mode": "expr", "expr": str(p_dn), "vel": 45, "acc": 80, "r": 0, "ref": "Base", "mod": "ABS"}},
                {"id": 8, "type": "GRIPPER", "indent": 0, "suppressed": False, "params": {"action": "release", "pos_deg": 45}},
                {"id": 9, "type": "MOVE_L", "indent": 0, "suppressed": False,
                 "params": {"target_mode": "expr", "expr": str(p_up), "vel": 60, "acc": 100, "r": 0, "ref": "Base", "mod": "ABS"}},
            ])
            poses = self.workcell.get("poses", {})
            ready_pose = "P4_Inspect_Ready" if "P4_Inspect_Ready" in poses else "P1_Home"
            if ready_pose in poses:
                cmds.append({"id": 10, "type": "MOVE_J", "indent": 0, "suppressed": False,
                             "params": {"target_mode": "pose", "target": ready_pose, "vel": 60, "acc": 120, "r": 0, "mod": "ABS"}})
        else:
            poses = self.workcell.get("poses", {})
            pose_name = place_key if place_key in poses else ("P1_Home" if "P1_Home" in poses else next(iter(poses), ""))
            if pose_name:
                cmds.append({"id": 6, "type": "MOVE_J", "indent": 0, "suppressed": False,
                             "params": {"target_mode": "pose", "target": pose_name, "vel": 60, "acc": 120, "r": 0, "mod": "ABS"}})
            cmds.append({"id": 7, "type": "GRIPPER", "indent": 0, "suppressed": False, "params": {"action": "release", "pos_deg": 45}})

        self._claim_control_from_studio()
        self.active_program = {
            "name": "VLM_Auto_PickPlace",
            "description": f"VLM+CV 자동 파지 ({res.get('label') or 'part'} → {place_key})",
            "commands": cmds,
        }
        run_ok, run_msg = self.runner.start()
        if not run_ok:
            return False, run_msg, res
        refined_tag = "CV정밀" if res.get("cv_refined") else "VLM"
        self._log(f"[VLM Pick&Place] ({refined_tag}) X={posx[0]} Y={posx[1]} Z={posx[2]} R={posx[4]}° → {place_key}", "OK")
        return True, f"VLM Pick & Place 시작 ({refined_tag}: X{posx[0]} Y{posx[1]} R{posx[4]}° → {place_key})", {"result": res, "place": place_key}

    def _yield_control_to_studio(self, source: str = "pen_drawing") -> None:
        """Called when Pen Drawing takes control: stop conflicting Pendant motion & ACT policy."""
        with self._lock:
            self._jog_active = False
            self._traj = None
            self._traj_paused = False
        self.runner.stop()
        self.policy.stop(f"{source} 제어권 전환")
        self._log(f"[제어권] {source} 모드로 전환 (펜던트 모션/ACT 자동 정지)", "INFO")
        self._notify()

    def _claim_control_from_studio(self) -> None:
        """Called when Pendant/ACT takes control in Real mode: stop drawing controller only."""
        if self.active_mode == "Real" and self.studio is not None:
            try:
                self.studio.stop_drawing_controllers()
            except Exception:
                pass

    def start_policy(
        self,
        model: str,
        checkpoint: str = "",
        duration_s: float = 15.0,
        publish_to_robot: bool = True,
    ) -> Tuple[bool, str]:
        with self._lock:
            ok, msg = self._can_start_motion(allow_from_safe_stop=False)
            if not ok:
                return False, msg
            hw_mode = self.active_mode
        if hw_mode == "Real":
            self._claim_control_from_studio()
            # Ensure camera is streaming to /camera1/image_raw/compressed for ACT policy
            self.vision.get_frame()
        ok, msg = self.policy.start(model, checkpoint, duration_s, hw_mode=hw_mode, publish_to_robot=publish_to_robot)
        self._log(f"[Policy] {msg}", "OK" if ok else "ERR")
        self._notify()
        return ok, msg

    def policy_action(self, action: str, body: Dict[str, Any]) -> Tuple[bool, str]:
        if action == "start":
            return self.start_policy(
                str(body.get("model", "act_stack_box_v2")),
                str(body.get("checkpoint", "")),
                float(body.get("duration_s", 15.0)),
                publish_to_robot=bool(body.get("publish_to_robot", True)),
            )
        if action == "pause":
            return self.policy.pause()
        if action == "resume":
            return self.policy.resume()
        if action == "stop":
            return self.policy.stop("사용자 정지")
        return False, f"알 수 없는 정책 동작: {action}"

    def bringup_action(self, action: str, body: Dict[str, Any]) -> Tuple[bool, str]:
        if action == "start_all":
            return self.bringup.start_all(
                init_position=bool(body.get("init_position", True)),
                auto_connect_real=bool(body.get("auto_connect_real", True)),
            )
        if action == "stop_driver":
            return self.bringup.stop_driver()
        if action == "refresh":
            self.bringup.snapshot(force=True)
            self._notify()
            return True, "시스템 상태를 갱신했습니다."
        return False, f"알 수 없는 bringup 동작: {action}"

    def shutdown(self) -> None:
        self.policy.stop("서버 종료")
        self.vision.shutdown()
        self._stop_evt.set()
        self.real_hal.disconnect()
        with self._lock:
            self._cond.notify_all()
