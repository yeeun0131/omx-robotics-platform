"""One-Click Hardware & AI System Bringup Manager for OMX Teach Pendant.

Automates the entire post-reboot startup sequence on ROS_DOMAIN_ID=38:
  1. Start Docker containers: open_manipulator, cyclo_intelligence, lerobot_server
  2. Start Zenoh ROS 2 router (rmw_zenohd, port 7447) if not listening
  3. Start Cyclo Intelligence Policy Runtime (s6-svc -u cyclo_intelligence)
  4. Auto-detect OMX-F follower USB port (via twin_drawing/server.py --find omx_f)
     and launch omx_f_follower_ai.launch.py on ROS_DOMAIN_ID=38 with init_position:=true
  5. Automatically connect the Teach Pendant to Real (Robot) mode once /joint_states is live
"""

from __future__ import annotations

import os
import shutil
import socket
import subprocess
import threading
import time
from pathlib import Path
from typing import Any, Callable, Dict, Optional, Tuple

OMX_ROOT = Path(__file__).resolve().parents[3]
TWIN_DIR = OMX_ROOT / "twin_drawing"
ROS_DOMAIN_ID = "38"


def _run(cmd: list[str], timeout: float = 8.0) -> Tuple[int, str]:
    try:
        p = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout, check=False)
        return p.returncode, ((p.stdout or "") + "\n" + (p.stderr or "")).strip()
    except Exception as exc:  # noqa: BLE001
        return -1, str(exc)


def _port_open(port: int) -> bool:
    try:
        with socket.create_connection(("127.0.0.1", port), timeout=0.35):
            return True
    except OSError:
        return False


def detect_follower_port() -> Optional[str]:
    """Auto-detect OMX-F follower port (/dev/ttyACM*) using twin_drawing/server.py --find omx_f."""
    srv = TWIN_DIR / "server.py"
    if srv.is_file():
        rc, out = _run(["python3", str(srv), "--find", "omx_f"], timeout=5.0)
        if rc == 0 and out:
            raw = out.splitlines()[-1].strip()
            if raw:
                real = os.path.realpath(raw)
                if os.path.exists(real):
                    return real
    for cand in ("/dev/ttyACM1", "/dev/ttyACM0"):
        if os.path.exists(cand):
            return cand
    return None


class BringupManager:
    """Monitors and orchestrates Docker + Zenoh + LeRobot + Cyclo + OMX-F bringup."""

    def __init__(
        self,
        log_cb: Callable[[str, str], None],
        notify_cb: Callable[[], None],
        connect_real_cb: Callable[[], Tuple[bool, str]],
        disconnect_real_cb: Callable[[], Tuple[bool, str]],
    ) -> None:
        self._log = log_cb
        self._notify = notify_cb
        self._connect_real = connect_real_cb
        self._disconnect_real = disconnect_real_cb
        self._lock = threading.RLock()
        self.busy: bool = False
        self.step_msg: str = "대기 중"
        self.last_error: str = ""
        self.detected_port: str = ""
        self._cache_ts: float = 0.0
        self._cache_status: Dict[str, Any] = {}

    def _probe_status(self) -> Dict[str, Any]:
        has_docker = bool(shutil.which("docker"))
        running: set[str] = set()
        if has_docker:
            rc, out = _run(["docker", "ps", "--format", "{{.Names}}"], timeout=2.5)
            if rc == 0:
                running = {ln.strip() for ln in out.splitlines() if ln.strip()}

        zenoh_up = _port_open(7447)
        driver_up = False
        cyclo_rt_up = False

        if "open_manipulator" in running:
            rc, out = _run(["docker", "exec", "open_manipulator", "pgrep", "-f", "ros2_control_node"], timeout=2.0)
            driver_up = rc == 0 and bool(out.strip())

        if "cyclo_intelligence" in running:
            rc, out = _run(["docker", "exec", "cyclo_intelligence", "pgrep", "-f", "cyclo_intelligence_bringup"], timeout=2.0)
            cyclo_rt_up = rc == 0 and bool(out.strip())

        ready = (
            "open_manipulator" in running
            and "cyclo_intelligence" in running
            and "lerobot_server" in running
            and zenoh_up
            and cyclo_rt_up
            and driver_up
        )
        return {
            "docker": has_docker,
            "open_manipulator": "open_manipulator" in running,
            "cyclo_intelligence": "cyclo_intelligence" in running,
            "lerobot_server": "lerobot_server" in running,
            "zenoh": zenoh_up,
            "cyclo_runtime": cyclo_rt_up,
            "omx_driver": driver_up,
            "domain_id": ROS_DOMAIN_ID,
            "ready": ready,
        }

    def snapshot(self, force: bool = False) -> Dict[str, Any]:
        now = time.monotonic()
        if force or now - self._cache_ts > 4.0:
            self._cache_status = self._probe_status()
            self._cache_ts = now
        with self._lock:
            return {
                **self._cache_status,
                "busy": self.busy,
                "step_msg": self.step_msg,
                "last_error": self.last_error,
                "detected_port": self.detected_port,
            }

    def _set_step(self, msg: str, level: str = "INFO") -> None:
        with self._lock:
            self.step_msg = msg
        self._log(f"[Bringup] {msg}", level)
        self._cache_ts = 0.0
        self._notify()

    def start_all(self, init_position: bool = True, auto_connect_real: bool = True) -> Tuple[bool, str]:
        with self._lock:
            if self.busy:
                return False, "이미 시스템 준비가 진행 중입니다."
            self.busy = True
            self.last_error = ""
            self.step_msg = "시스템 준비 시작..."
        self._notify()
        threading.Thread(
            target=self._run_bringup,
            args=(init_position, auto_connect_real),
            daemon=True,
        ).start()
        return True, "원클릭 시스템 준비를 시작했습니다 (Domain 38)"

    def _run_bringup(self, init_position: bool, auto_connect_real: bool) -> None:
        try:
            # 1. Start Docker containers
            for cname in ("open_manipulator", "cyclo_intelligence", "lerobot_server"):
                self._set_step(f"1/5 컨테이너 확인 및 시작: {cname}")
                rc, out = _run(["docker", "ps", "--format", "{{.Names}}"], timeout=3.0)
                if rc != 0:
                    raise RuntimeError(f"Docker 접근 실패: {out}")
                if cname not in {ln.strip() for ln in out.splitlines()}:
                    rc2, out2 = _run(["docker", "start", cname], timeout=12.0)
                    if rc2 != 0:
                        raise RuntimeError(f"{cname} 시작 실패: {out2}")
                    time.sleep(1.5)

            # 2. Zenoh router (port 7447)
            if not _port_open(7447):
                self._set_step("2/5 Zenoh 라우터(rmw_zenohd, 7447) 시작 중...")
                _run(["docker", "exec", "-d", "open_manipulator", "bash", "-ic", "ros2 run rmw_zenoh_cpp rmw_zenohd"], timeout=5.0)
                for _ in range(15):
                    if _port_open(7447):
                        break
                    time.sleep(0.3)
                if not _port_open(7447):
                    raise RuntimeError("Zenoh 라우터(7447)가 열리지 않았습니다.")
            else:
                self._set_step("2/5 Zenoh 라우터(7447) 실행 중 확인")

            # 3. Cyclo Intelligence Policy Runtime (Domain 38)
            self._set_step("3/5 Cyclo 정책 런타임(Domain 38) 시작 중...")
            _run(["docker", "exec", "cyclo_intelligence", "/command/s6-svc", "-d", "/run/service/orchestrator"], timeout=4.0)
            _run(["docker", "exec", "cyclo_intelligence", "/command/s6-svc", "-u", "/run/service/cyclo_intelligence"], timeout=4.0)

            # 4. OMX-F Follower Driver (Domain 38)
            # If Leader+Follower (omx_ai.launch.py) is active, stop it first so Leader stops overriding /leader/joint_trajectory
            rc_both, out_both = _run(
                ["docker", "exec", "open_manipulator", "pgrep", "-f", "omx_ai\\.launch\\.py|omx_l_leader|OMXLSystem"],
                timeout=2.0,
            )
            if rc_both == 0 and out_both.strip():
                self._set_step("4/5 리더+팔로워(omx_ai) 종료 후 팔로워 단독 모드로 전환 중...", "WARN")
                _run(
                    ["docker", "exec", "open_manipulator", "pkill", "-INT", "-f", "omx_ai\\.launch\\.py|omx_l_leader|ros2_control_node"],
                    timeout=4.0,
                )
                for _ in range(12):
                    rc_chk, out_chk = _run(["docker", "exec", "open_manipulator", "pgrep", "-f", "ros2_control_node"], timeout=2.0)
                    if rc_chk != 0 or not out_chk.strip():
                        break
                    time.sleep(0.25)
                time.sleep(0.3)

            rc_drv, out_drv = _run(["docker", "exec", "open_manipulator", "pgrep", "-f", "ros2_control_node"], timeout=2.0)
            if rc_drv != 0 or not out_drv.strip():
                self._set_step("4/5 OMX-F 팔로워 USB 포트 자동 탐색 중...")
                port = detect_follower_port()
                if not port:
                    raise RuntimeError("OMX-F 팔로워 USB 포트(/dev/ttyACM*)를 찾지 못했습니다. 전원·케이블을 확인하세요.")
                with self._lock:
                    self.detected_port = port
                init_flag = "true" if init_position else "false"
                self._set_step(f"4/5 OMX-F 드라이버 실행 중 ({port}, Domain {ROS_DOMAIN_ID}, init={init_flag})...")
                launch_cmd = (
                    f"export ROS_DOMAIN_ID={ROS_DOMAIN_ID} RMW_IMPLEMENTATION=rmw_zenoh_cpp; "
                    "source /opt/ros/jazzy/setup.bash; source /root/ros2_ws/install/setup.bash 2>/dev/null || true; "
                    f"ros2 launch open_manipulator_bringup omx_f_follower_ai.launch.py port_name:={port} init_position:={init_flag} "
                    ">/tmp/omx_pendant_bringup.log 2>&1"
                )
                rc_l, out_l = _run(["docker", "exec", "-d", "-e", f"ROS_DOMAIN_ID={ROS_DOMAIN_ID}", "open_manipulator", "bash", "-c", launch_cmd], timeout=5.0)
                if rc_l != 0:
                    raise RuntimeError(f"드라이버 실행 실패: {out_l}")
                time.sleep(3.0)
            else:
                self._set_step("4/5 OMX-F 드라이버 이미 실행 중 확인")

            # 5. Connect Teach Pendant to Real (Robot) mode
            if auto_connect_real:
                self._set_step("5/5 티칭펜던트 실물(Robot) 모드 연결 중...")
                ok = False
                msg = ""
                for _ in range(3):
                    ok, msg = self._connect_real()
                    if ok:
                        break
                    time.sleep(1.5)
                if not ok:
                    raise RuntimeError(f"드라이버는 시작했으나 실물 연결 대기 초과: {msg}")

            self._set_step("✔ 모든 시스템 준비 완료 (Domain 38 · Robot 연결됨)", "OK")
        except Exception as exc:  # noqa: BLE001
            with self._lock:
                self.last_error = str(exc)
                self.step_msg = f"오류: {exc}"
            self._log(f"[Bringup] 실패: {exc}", "ERR")
        finally:
            with self._lock:
                self.busy = False
            self._cache_ts = 0.0
            self._notify()

    def stop_driver(self) -> Tuple[bool, str]:
        self._disconnect_real()
        _run(
            ["docker", "exec", "open_manipulator", "pkill", "-INT", "-f", "omx_ai\\.launch\\.py|omx_f_follower_ai\\.launch\\.py|omx_f\\.launch\\.py|omx_l_leader|ros2_control_node"],
            timeout=4.0,
        )
        self._set_step("OMX 드라이버 정지됨 (Virtual 모드 전환)", "WARN")
        return True, "OMX 드라이버를 정지하고 Virtual 모드로 전환했습니다."
