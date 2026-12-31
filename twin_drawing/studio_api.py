#!/usr/bin/env python3
"""Studio backend API for OMX Digital Twin: Docker ROS bridge, Terminator launcher, shapes, safety."""

from __future__ import annotations

import json
import os
import shlex
import shutil
import socket
import subprocess
import sys
import tempfile
import threading
import time
import webbrowser
from collections import deque
from datetime import datetime
from pathlib import Path

STUDIO_DIR = Path(__file__).resolve().parent
ROS_NODES_DIR = STUDIO_DIR / "ros_nodes"
RT_CTRL_DIR = STUDIO_DIR.parent / "rt_controller"
if str(ROS_NODES_DIR) not in sys.path:
    sys.path.insert(0, str(ROS_NODES_DIR))

from shape_publisher import DEFAULT_BOUNDS, generate_strokes_xy, load_strokes3d, strokes3d_to_pose_xyz, strokes_to_pose_xyz, validate_points

DEFAULT_DOCKER_DIR = Path.home() / "open_manipulator" / "docker"
REMOTE_STUDIO_DIR = "/tmp/omx_studio"
UNIFIED_ROS_DOMAIN = os.environ.get("OMX_ROS_DOMAIN_ID", "38")


def _port_open(port: int) -> bool:
    try:
        with socket.create_connection(("127.0.0.1", port), timeout=0.3):
            return True
    except OSError:
        return False


def _container_proc_running(container: str, pattern: str) -> bool:
    try:
        res = subprocess.run(
            ["docker", "exec", container, "pgrep", "-f", pattern],
            capture_output=True,
            text=True,
            timeout=2,
            check=False,
        )
        return res.returncode == 0 and bool((res.stdout or "").strip())
    except Exception:
        return False


def _detect_driver_mode(container: str) -> str:
    """Detect active OMX driver mode inside container: 'both' (Leader+Follower), 'follower', or 'none'."""
    if _container_proc_running(container, "omx_ai\\.launch\\.py|omx_l_leader|OMXLSystem"):
        return "both"
    if _container_proc_running(container, "ros2_control_node"):
        return "follower"
    return "none"


def _stop_arm_drivers(container: str, wait_sec: float = 3.5) -> None:
    """Stop active OMX arm launch/driver processes while keeping shared Zenoh (7447) alive."""
    pattern = "omx_ai\\.launch\\.py|omx_f_follower_ai\\.launch\\.py|omx_f\\.launch\\.py|omx_l_leader|ros2_control_node"
    subprocess.run(
        ["docker", "exec", container, "pkill", "-INT", "-f", pattern],
        capture_output=True,
        check=False,
    )
    deadline = time.monotonic() + wait_sec
    while time.monotonic() < deadline:
        if not _container_proc_running(container, "ros2_control_node"):
            break
        time.sleep(0.25)
    # Give USB serial (/dev/ttyACM*) a moment to settle after process exit
    time.sleep(0.3)


def find_terminal_emulator() -> str | None:
    for term in ("terminator", "gnome-terminal", "xfce4-terminal", "konsole", "xterm"):
        if shutil.which(term):
            return term
    return None


def list_running_containers() -> list[str]:
    if not shutil.which("docker"):
        return []
    try:
        res = subprocess.run(
            ["docker", "ps", "--format", "{{.Names}}"],
            capture_output=True,
            text=True,
            timeout=4,
            check=False,
        )
        if res.returncode != 0:
            return []
        return [line.strip() for line in res.stdout.splitlines() if line.strip()]
    except Exception:
        return []


def pick_default_container(containers: list[str]) -> str | None:
    for name in containers:
        low = name.lower()
        if "open_manipulator" in low or "omx" in low or "robotis" in low:
            return name
    return containers[0] if containers else None


class StudioController:
    """Manages Docker ROS /joint_states bridge, Terminator launches, shapes, and E-Stop."""

    def __init__(self, hub, ros_getter=None, on_take_control=None) -> None:
        self.hub = hub
        self.ros_getter = ros_getter
        self.on_take_control = on_take_control
        self.terminal_bin = find_terminal_emulator()
        self.logs: deque[dict[str, str]] = deque(maxlen=60)
        self._lock = threading.Lock()

        # Docker ROS /joint_states bridge state
        self.bridge_enabled = False
        self.bridge_container = "open_manipulator"
        self.bridge_proc: subprocess.Popen | None = None
        self.bridge_status = "stopped"
        self.bridge_hz = 0
        self._bridge_stop = threading.Event()
        self._bridge_thread: threading.Thread | None = None

        self.log(f"Studio 초기화 완료 (터미널: {self.terminal_bin or '미감지'})", "ok")

    def _release_host_usb(self) -> None:
        if hasattr(self.hub, "pause_usb"):
            self.hub.pause_usb()
            time.sleep(0.25)

    def _detect_omx_f_port(self) -> str:
        """Detect which /dev/ttyACM* holds OMX-F (motor ID 11..16); falls back to /dev/ttyACM0."""
        import glob
        from dxl import Bus

        ports = sorted(glob.glob("/dev/ttyACM*"))
        if len(ports) <= 1:
            return ports[0] if ports else "/dev/ttyACM0"
        for p in ports:
            bus = None
            try:
                bus = Bus(p)
                if bus.ping(11) or bus.ping(12):
                    return p
            except Exception:
                pass
            finally:
                if bus:
                    bus.close()
        return ports[0]

    def log(self, msg: str, level: str = "info") -> None:
        ts = datetime.now().strftime("%H:%M:%S")
        with self._lock:
            self.logs.append({"t": ts, "msg": msg, "level": level})
        print(f"[studio {ts}] {msg}", flush=True)

    def _allow_xhost(self) -> None:
        if shutil.which("xhost"):
            subprocess.run(["xhost", "+local:docker"], capture_output=True, text=True, check=False)

    def _sync_scripts(self, container: str) -> bool:
        try:
            subprocess.run(
                ["docker", "exec", container, "mkdir", "-p", REMOTE_STUDIO_DIR],
                check=True,
                capture_output=True,
                text=True,
                timeout=8,
            )
            for fname in ("shape_publisher.py", "pen_trail_node.py", "ros_bridge_node.py", "omx_rt_bridge_node.py"):
                src = ROS_NODES_DIR / fname
                if not src.is_file():
                    src = STUDIO_DIR / fname
                if src.is_file():
                    subprocess.run(
                        ["docker", "cp", str(src), f"{container}:{REMOTE_STUDIO_DIR}/{fname}"],
                        check=True,
                        capture_output=True,
                        text=True,
                        timeout=8,
                    )
            return True
        except Exception as exc:
            self.log(f"스크립트 동기화 실패({container}): {exc}", "err")
            return False

    def _ensure_rust_binary(self, container: str) -> tuple[bool, str]:
        """Ensure `/tmp/omx_rt_ctrl/target/release/omx_rt_ctrl` exists inside container."""
        bin_path = "/tmp/omx_rt_ctrl/target/release/omx_rt_ctrl"
        chk = subprocess.run(
            ["docker", "exec", container, "test", "-x", bin_path],
            capture_output=True,
            check=False,
        )
        if chk.returncode == 0:
            return True, bin_path
        src_dir = RT_CTRL_DIR
        if not src_dir.is_dir():
            return False, f"Rust 소스 폴더를 찾을 수 없습니다: {src_dir}"
        try:
            subprocess.run(["docker", "exec", container, "rm", "-rf", "/tmp/omx_rt_ctrl"], check=True, timeout=8)
            subprocess.run(["docker", "cp", str(src_dir), f"{container}:/tmp/omx_rt_ctrl"], check=True, timeout=15)
            build_cmd = 'export PATH="$HOME/.cargo/bin:$PATH"; cd /tmp/omx_rt_ctrl && cargo build --release'
            res = subprocess.run(
                ["docker", "exec", container, "bash", "-c", build_cmd],
                capture_output=True,
                text=True,
                timeout=120,
                check=False,
            )
            if res.returncode != 0:
                return False, f"Rust 빌드 실패: {(res.stderr or res.stdout).strip()[-200:]}"
            return True, bin_path
        except Exception as exc:
            return False, f"Rust 빌드 오류: {exc}"

    def _spawn_terminal_script(self, title: str, body_lines: list[str]) -> tuple[bool, str]:
        if not self.terminal_bin:
            return False, "지원되는 터미널 에뮬레이터(terminator/gnome-terminal)가 없습니다."
        fd, runner_path = tempfile.mkstemp(prefix="omx_twin_term_", suffix=".sh")
        with os.fdopen(fd, "w", encoding="utf-8") as f:
            f.write("#!/usr/bin/env bash\n")
            f.write(f"rm -f {shlex.quote(runner_path)}\n")
            for line in body_lines:
                f.write(f"{line}\n")
            f.write('echo; echo "[프로세스 종료됨 - 창을 유지합니다]"\n')
            f.write("exec bash\n")
        os.chmod(runner_path, 0o755)

        try:
            if self.terminal_bin == "terminator":
                args = ["terminator", "-T", title, "-x", runner_path]
            elif self.terminal_bin == "gnome-terminal":
                args = ["gnome-terminal", f"--title={title}", "--", runner_path]
            elif self.terminal_bin == "xfce4-terminal":
                args = ["xfce4-terminal", f"--title={title}", "-e", runner_path]
            elif self.terminal_bin == "konsole":
                args = ["konsole", "-p", f"tabtitle={title}", "-e", runner_path]
            else:
                args = ["xterm", "-T", title, "-e", runner_path]
            subprocess.Popen(args, start_new_session=True)
            return True, f"[{title}] 실행됨 ({self.terminal_bin})"
        except Exception as exc:
            return False, f"터미널 실행 실패: {exc}"

    def _open_container_terminal(self, title: str, ros_cmd: str | None, container: str) -> tuple[bool, str]:
        env_flags: list[str] = ["-e", f"ROS_DOMAIN_ID={UNIFIED_ROS_DOMAIN}", "-e", "RMW_IMPLEMENTATION=rmw_zenoh_cpp"]
        display = os.environ.get("DISPLAY")
        if display:
            env_flags.extend(["-e", f"DISPLAY={display}"])

        setup = (
            f"export ROS_DOMAIN_ID={UNIFIED_ROS_DOMAIN} RMW_IMPLEMENTATION=rmw_zenoh_cpp; "
            'source /opt/ros/"${ROS_DISTRO:-jazzy}"/setup.bash 2>/dev/null || true; '
            "source ~/ros2_ws/install/setup.bash 2>/dev/null || true; "
        )
        if ros_cmd:
            inner = (
                f"{setup}"
                f'echo "=== {title} (Domain {UNIFIED_ROS_DOMAIN}) ==="; '
                f'echo ">> {ros_cmd}"; '
                f"{ros_cmd}; "
                'echo; echo "[프로세스 종료됨 - 컨테이너 쉘 유지]"; exec bash'
            )
        else:
            inner = f"{setup}exec bash"

        docker_cmd = ["docker", "exec", "-it", *env_flags, container, "bash", "-ic", inner]
        host_cmd_str = " ".join(shlex.quote(a) for a in docker_cmd)
        return self._spawn_terminal_script(title, [host_cmd_str])

    def _run_container_oneshot(self, container: str, ros_cmd: str, label: str, timeout: int = 15) -> tuple[bool, str]:
        full_cmd = (
            f"export ROS_DOMAIN_ID={UNIFIED_ROS_DOMAIN} RMW_IMPLEMENTATION=rmw_zenoh_cpp; "
            'source /opt/ros/"${ROS_DISTRO:-jazzy}"/setup.bash 2>/dev/null || true; '
            "source ~/ros2_ws/install/setup.bash 2>/dev/null || true; "
            f"{ros_cmd}"
        )
        try:
            res = subprocess.run(
                ["docker", "exec", "-e", f"ROS_DOMAIN_ID={UNIFIED_ROS_DOMAIN}", container, "bash", "-ic", full_cmd],
                capture_output=True,
                text=True,
                timeout=timeout,
                check=False,
            )
            if res.returncode == 0:
                out = (res.stdout or "").strip()
                msg = out.splitlines()[-1] if out else "완료"
                self.log(f"[{label}] {msg}", "ok")
                return True, out or "완료"
            err = (res.stderr or res.stdout or f"exit {res.returncode}").strip()
            self.log(f"[{label}] 실패: {err}", "err")
            return False, err
        except Exception as exc:
            self.log(f"[{label}] 오류: {exc}", "err")
            return False, str(exc)

    # ---------- Docker ROS /joint_states bridge ----------
    def set_bridge(self, enabled: bool, container: str | None = None) -> dict:
        if container:
            self.bridge_container = container
        if enabled:
            self.start_bridge(self.bridge_container)
        else:
            self.stop_bridge()
        return self.get_status()

    def start_bridge(self, container: str) -> None:
        self.stop_bridge()
        containers = list_running_containers()
        if container not in containers:
            picked = pick_default_container(containers)
            if not picked:
                self.bridge_status = "no_container"
                self.log("ROS 브리지 시작 실패: 실행 중인 Docker 컨테이너가 없습니다.", "warn")
                return
            container = picked
        self.bridge_container = container
        if not self._sync_scripts(container):
            self.bridge_status = "sync_error"
            return

        self.bridge_enabled = True
        self.bridge_status = "connecting"
        self._bridge_stop.clear()
        self._bridge_thread = threading.Thread(target=self._bridge_loop, args=(container,), daemon=True)
        self._bridge_thread.start()
        self.log(f"ROS /joint_states 실시간 동기화 시작 ({container})", "ok")

    def stop_bridge(self) -> None:
        self.bridge_enabled = False
        self._bridge_stop.set()
        proc = self.bridge_proc
        self.bridge_proc = None
        if proc and proc.poll() is None:
            try:
                proc.terminate()
                proc.wait(timeout=2)
            except Exception:
                try:
                    proc.kill()
                except Exception:
                    pass
        self.bridge_status = "stopped"
        self.bridge_hz = 0

    def _bridge_loop(self, container: str) -> None:
        cmd = (
            f"export ROS_DOMAIN_ID={UNIFIED_ROS_DOMAIN} RMW_IMPLEMENTATION=rmw_zenoh_cpp; "
            'source /opt/ros/"${ROS_DISTRO:-jazzy}"/setup.bash 2>/dev/null || true; '
            "source ~/ros2_ws/install/setup.bash 2>/dev/null || true; "
            f"python3 -u {REMOTE_STUDIO_DIR}/ros_bridge_node.py"
        )
        while not self._bridge_stop.is_set():
            try:
                proc = subprocess.Popen(
                    ["docker", "exec", "-i", "-e", f"ROS_DOMAIN_ID={UNIFIED_ROS_DOMAIN}", container, "bash", "-ic", cmd],
                    stdout=subprocess.PIPE,
                    stderr=subprocess.PIPE,
                    text=True,
                    bufsize=1,
                )
                self.bridge_proc = proc
                self.bridge_status = "running"
                times: list[float] = []
                assert proc.stdout is not None
                for line in proc.stdout:
                    if self._bridge_stop.is_set():
                        break
                    line = line.strip()
                    if not line.startswith("{"):
                        continue
                    try:
                        data = json.loads(line)
                    except ValueError:
                        continue
                    now = time.monotonic()
                    times = [t for t in times if now - t < 1.0] + [now]
                    self.bridge_hz = len(times)
                    self.hub.set_pen(data.get("pen"))
                    for arm_name, deg_map in data.items():
                        if isinstance(deg_map, dict) and deg_map:
                            self.hub.put(arm_name, deg_map, self.bridge_hz)
                proc.wait(timeout=2)
            except Exception as exc:
                self.bridge_status = f"error: {exc}"
            finally:
                self.bridge_proc = None
            if not self._bridge_stop.is_set():
                self.bridge_status = "reconnecting"
                time.sleep(2.0)

    # ---------- HTTP API handlers ----------
    def _get_pid_profile(self, container: str) -> str:
        """Returns 'stock', 'tuned', or 'unknown' by inspecting omx_f.ros2_control.xacro."""
        try:
            res = subprocess.run(
                [
                    "docker", "exec", container, "bash", "-c",
                    'grep -m1 "Position I Gain" /root/ros2_ws/src/open_manipulator/open_manipulator_description/ros2_control/omx_f.ros2_control.xacro 2>/dev/null',
                ],
                capture_output=True,
                text=True,
                timeout=3,
                check=False,
            )
            out = res.stdout or ""
            if ">1000<" in out:
                return "stock"
            if ">220<" in out or ">300<" in out or ">80<" in out:
                return "tuned"
        except Exception:
            pass
        return "unknown"

    def get_status(self) -> dict:
        containers = list_running_containers()
        default_c = pick_default_container(containers) or "open_manipulator"
        with self._lock:
            logs = list(self.logs)
        return {
            "containers": containers,
            "default_container": default_c,
            "terminal": self.terminal_bin,
            "pid_profile": self._get_pid_profile(default_c) if default_c in containers else "unknown",
            "bridge": {
                "enabled": self.bridge_enabled,
                "status": self.bridge_status,
                "container": self.bridge_container,
                "hz": self.bridge_hz,
            },
            "bounds": DEFAULT_BOUNDS,
            "logs": logs,
        }

    def handle_docker_start(self, body: dict) -> tuple[bool, str]:
        mode = body.get("mode", "all")
        self._allow_xhost()
        if mode == "xhost":
            self.log("xhost +local:docker 허용 완료", "ok")
            return True, "xhost 허용 완료"
        if mode == "omx":
            script = DEFAULT_DOCKER_DIR / "container.sh"
            if not script.is_file():
                msg = f"{script} 파일을 찾을 수 없습니다."
                self.log(msg, "err")
                return False, msg
            res = subprocess.run(
                ["bash", "-c", f"cd {shlex.quote(str(DEFAULT_DOCKER_DIR))} && ./container.sh start"],
                capture_output=True,
                text=True,
                check=False,
            )
            ok = res.returncode == 0
            msg = "open_manipulator 컨테이너 시작 완료" if ok else (res.stderr or res.stdout).strip()
            self.log(msg, "ok" if ok else "err")
            return ok, msg

        # Default: start all 3 containers from cheat-sheet
        res = subprocess.run(
            ["docker", "start", "open_manipulator", "cyclo_intelligence", "lerobot_server"],
            capture_output=True,
            text=True,
            check=False,
        )
        ok = res.returncode == 0
        out = (res.stdout or res.stderr).strip().replace("\n", ", ")
        msg = f"컨테이너 시작: {out}" if ok else f"컨테이너 시작 오류: {out}"
        self.log(msg, "ok" if ok else "err")
        return ok, msg

    def handle_terminal(self, body: dict) -> tuple[bool, str]:
        action = str(body.get("action", ""))
        container = str(body.get("container") or pick_default_container(list_running_containers()) or "open_manipulator")
        mock = bool(body.get("mock", True))
        start_rviz = bool(body.get("start_rviz", False))
        marker = bool(body.get("marker", True))
        image_mode = bool(body.get("image_mode", False))
        drawing_height = float(body.get("drawing_height", 0.025))
        video_device = str(body.get("video_device", "/dev/video1")).strip() or "/dev/video1"
        color = str(body.get("color", "cyan")).strip() or "cyan"

        # Host-side omx-twin launch commands
        if action == "twin_run":
            ok, msg = self._spawn_terminal_script(
                "OMX Platform (run.sh)",
                [f"cd {shlex.quote(str(STUDIO_DIR.parent))} && bash run.sh"],
            )
            self.log(msg, "ok" if ok else "err")
            return ok, msg
        if action == "twin_ros":
            ok, msg = self._spawn_terminal_script(
                "OMX Twin ROS (scripts/run_ros.sh)",
                [f"cd {shlex.quote(str(STUDIO_DIR.parent))} && bash scripts/run_ros.sh"],
            )
            self.log(msg, "ok" if ok else "err")
            return ok, msg
        if action == "open_cyclo_web":
            webbrowser.open("http://localhost:7080")
            self.log("Cyclo 웹 열기: http://localhost:7080", "ok")
            return True, "http://localhost:7080 열기 완료"

        # Single container terminals (idempotent: reuse already-running shared services on Domain 38)
        if action == "t0":
            if _port_open(7447):
                msg = "[T0: Zenoh Router] 이미 실행 중 (7447) — 기존 라우터 재사용"
                self.log(msg, "ok")
                return True, msg
            ok, msg = self._open_container_terminal("T0: Zenoh Router", "ros2 run rmw_zenoh_cpp rmw_zenohd", container)
        elif action == "t1":
            drv_mode = _detect_driver_mode(container)
            if drv_mode == "follower":
                msg = f"[T1: OMX Follower Bringup] 이미 실행 중 (Domain {UNIFIED_ROS_DOMAIN}) — 기존 드라이버 재사용"
                self.log(msg, "ok")
                return True, msg
            if drv_mode == "both":
                self.log("리더+팔로워(omx_ai) 실행 중 감지 — 팔로워 단독 모드로 자동 전환합니다", "warn")
                _stop_arm_drivers(container)
            self._allow_xhost()
            if mock:
                rviz_flag = "true" if start_rviz else "false"
                cmd = f"ros2 launch open_manipulator_bringup omx_f.launch.py start_rviz:={rviz_flag} use_mock_hardware:=true"
            else:
                self._release_host_usb()
                port = self._detect_omx_f_port()
                self.log(f"실기 OMX-F 포트 감지: {port} (호스트 USB 잠금 해제 완료)", "ok")
                cmd = f"ros2 launch open_manipulator_bringup omx_f.launch.py port_name:={shlex.quote(port)}"
            ok, msg = self._open_container_terminal("T1: OMX Follower Bringup", cmd, container)
        elif action == "t1_both":
            drv_mode = _detect_driver_mode(container)
            if drv_mode == "both":
                msg = f"[OMX Leader + Follower] 이미 실행 중 (Domain {UNIFIED_ROS_DOMAIN}) — 재사용"
                self.log(msg, "ok")
                return True, msg
            if self.on_take_control:
                try:
                    self.on_take_control("leader_follower")
                except Exception:
                    pass
            self.stop_drawing_controllers(container)
            if drv_mode == "follower":
                self.log("기존 팔로워 단독 드라이버를 정리하고 리더+팔로워(omx_ai)로 전환합니다", "warn")
                _stop_arm_drivers(container)
            self._allow_xhost()
            self._release_host_usb()
            cmd = "ros2 launch open_manipulator_bringup omx_ai.launch.py"
            ok, msg = self._open_container_terminal("OMX Leader + Follower (omx_ai)", cmd, container)
        elif action == "t2":
            if _container_proc_running(container, "cyclo_motion_controller"):
                msg = "[T2: Cyclo Control] 이미 실행 중 — 재사용"
                self.log(msg, "ok")
                return True, msg
            flag = " start_interactive_marker:=true" if marker else ""
            cmd = f"ros2 launch cyclo_motion_controller_ros omx_controller.launch.py{flag}"
            ok, msg = self._open_container_terminal("T2: Cyclo Control", cmd, container)
        elif action == "t3":
            if self.on_take_control:
                try:
                    self.on_take_control("pen_drawing")
                except Exception:
                    pass
            use_rust = bool(body.get("use_rust_ctrl", True))
            control_hz = int(body.get("control_hz", 250))
            if image_mode:
                cmd = f"ros2 launch open_manipulator_playground omx_drawing.launch.py drawing_height:={drawing_height}"
                ok, msg = self._open_container_terminal("T3: OMX Drawing Controller (Image)", cmd, container)
            elif use_rust:
                if not self._sync_scripts(container):
                    return False, "omx_rt_bridge_node.py 동기화 실패"
                ok_bin, bin_or_err = self._ensure_rust_binary(container)
                if not ok_bin:
                    self.log(bin_or_err, "err")
                    return False, bin_or_err
                # Clean up any previous Rust RT bridge/daemon AND omx_movel_controller_node
                # (omx_movel_controller_node spams /leader/joint_trajectory at 100Hz and blocks T3 on omx_f_follower_ai!)
                subprocess.run(
                    ["docker", "exec", container, "pkill", "-INT", "-f", "omx_rt_bridge_node|omx_rt_ctrl|omx_movel_controller_node|interactive_marker_node"],
                    capture_output=True,
                    check=False,
                )
                time.sleep(0.2)
                mock_flag = "true" if mock else "false"
                cmd = (
                    f"python3 {REMOTE_STUDIO_DIR}/omx_rt_bridge_node.py --ros-args "
                    f"-p trajectory_topic:=/drawing_trajectory -p drawing_z:={drawing_height} "
                    f"-p control_hz:={control_hz} -p mock_hardware:={mock_flag} "
                    f"-p rust_bin:={shlex.quote(bin_or_err)}"
                )
                ok, msg = self._open_container_terminal(f"T3: Rust RT Controller ({control_hz}Hz PID-MPC)", cmd, container)
            else:
                cmd = (
                    "ros2 run open_manipulator_playground omx_trajectory_controller_node.py --ros-args "
                    f"-p trajectory_topic:=/drawing_trajectory -p drawing_z:={drawing_height} "
                    "-p approach_duration:=2.0 -p home_duration:=4.0 -p joint5_angle:=90.0 "
                    "-p drawing_segment_dur:=0.09 -p resample_step:=0.002"
                )
                ok, msg = self._open_container_terminal("T3: OMX Drawing Controller (Legacy)", cmd, container)
        elif action == "t3_bench":
            ok_bin, bin_or_err = self._ensure_rust_binary(container)
            if not ok_bin:
                self.log(bin_or_err, "err")
                return False, bin_or_err
            ok, msg = self._open_container_terminal("Rust RT Benchmark (250/500Hz)", bin_or_err, container)
        elif action == "t4":
            if _container_proc_running(container, "pen_trail_node.py"):
                msg = "[T4: 3D Pen Trail] 이미 실행 중 — 재사용"
                self.log(msg, "ok")
                return True, msg
            if not self._sync_scripts(container):
                return False, "pen_trail_node.py 복사 실패"
            cmd = f"python3 {REMOTE_STUDIO_DIR}/pen_trail_node.py --ros-args -p drawing_z:={drawing_height} -p color:={shlex.quote(color)}"
            ok, msg = self._open_container_terminal("T4: 3D Pen Trail (RViz)", cmd, container)
        elif action == "shell":
            ok, msg = self._open_container_terminal("OMX Container Shell", None, container)
        elif action == "ai_t1":
            if _port_open(7447):
                msg = "[AI T1: Zenoh] 이미 실행 중 (7447) — 재사용"
                self.log(msg, "ok")
                return True, msg
            ok, msg = self._open_container_terminal("AI T1: Zenoh (zenohd)", "ros2 run rmw_zenoh_cpp rmw_zenohd", "open_manipulator")
        elif action == "ai_t2a":
            drv_mode = _detect_driver_mode("open_manipulator")
            if drv_mode == "both":
                msg = f"[AI T2-A: Leader+Follower] 이미 실행 중 (Domain {UNIFIED_ROS_DOMAIN}) — 재사용"
                self.log(msg, "ok")
                return True, msg
            if self.on_take_control:
                try:
                    self.on_take_control("leader_follower")
                except Exception:
                    pass
            self.stop_drawing_controllers("open_manipulator")
            if drv_mode == "follower":
                self.log("기존 팔로워 단독 드라이버를 정리하고 리더+팔로워(omx_ai)로 전환합니다", "warn")
                _stop_arm_drivers("open_manipulator")
            self._release_host_usb()
            ok, msg = self._open_container_terminal(
                "AI T2-A: Leader+Follower (omx_ai)",
                "ros2 launch open_manipulator_bringup omx_ai.launch.py",
                "open_manipulator",
            )
        elif action == "ai_t2b":
            drv_mode = _detect_driver_mode("open_manipulator")
            if drv_mode == "follower":
                msg = f"[AI T2-B: Follower AI] 이미 실행 중 (Domain {UNIFIED_ROS_DOMAIN}) — 기존 드라이버 재사용"
                self.log(msg, "ok")
                return True, msg
            if drv_mode == "both":
                self.log("리더+팔로워(omx_ai)를 종료하고 팔로워 단독(AI) 드라이버로 전환합니다", "warn")
                _stop_arm_drivers("open_manipulator")
            self._release_host_usb()
            port = self._detect_omx_f_port()
            ok, msg = self._open_container_terminal(
                "AI T2-B: Follower AI",
                f"ros2 launch open_manipulator_bringup omx_f_follower_ai.launch.py port_name:={shlex.quote(port)} init_position:=true",
                "open_manipulator",
            )
        elif action == "ai_t3":
            if _container_proc_running("open_manipulator", "usb_cam_node"):
                msg = f"[AI T3: Camera ({video_device})] 이미 실행 중 — 재사용"
                self.log(msg, "ok")
                return True, msg
            cmd = f"ros2 launch open_manipulator_bringup camera_usb_cam.launch.py video_device:={shlex.quote(video_device)}"
            ok, msg = self._open_container_terminal(f"AI T3: Camera ({video_device})", cmd, "open_manipulator")
        elif action == "ai_t4":
            if _container_proc_running("cyclo_intelligence", "cyclo_intelligence_bringup"):
                msg = "[AI T4: Cyclo Intelligence] 이미 실행 중 — 재사용"
                self.log(msg, "ok")
                return True, msg
            self._allow_xhost()
            ok, msg = self._open_container_terminal("AI T4: Cyclo Intelligence", "cyclo_intelligence", "cyclo_intelligence")
        elif action == "ai_t5":
            ok, msg = self._open_container_terminal("AI T5: Command Shell", None, "open_manipulator")
        elif action in ("preset_drawing_all", "preset_both_arm", "preset_ai_teleop", "preset_ai_record", "preset_ai_test", "preset_ai_cmd"):
            # Note: Rust RT Controller (t3) computes its own IK/trajectory directly; launching t2 (omx_movel_controller_node)
            # spams /leader/joint_trajectory at 100Hz and blocks t3 when running on omx_f_follower_ai.
            drawing_steps = [("t0", 2.0), ("t1", 7.0), ("t3", 0.0)] if bool(body.get("use_rust_ctrl", True)) and not image_mode else [("t0", 2.0), ("t1", 7.0), ("t2", 2.5), ("t3", 0.0)]
            seq_map = {
                "preset_drawing_all": drawing_steps,
                "preset_both_arm": [("ai_t1", 2.0), ("ai_t2a", 0.0)],
                "preset_ai_teleop": [("ai_t1", 2.0), ("ai_t2a", 0.0)],
                "preset_ai_record": [("ai_t1", 2.0), ("ai_t2a", 4.0), ("ai_t3", 2.0), ("ai_t4", 0.0)],
                "preset_ai_test": [("ai_t1", 2.0), ("ai_t2b", 4.0), ("ai_t3", 2.0), ("ai_t4", 0.0)],
                "preset_ai_cmd": [("ai_t1", 2.0), ("ai_t2b", 4.0), ("ai_t5", 0.0)],
            }
            steps = seq_map[action]
            self.log(f"프리셋 순차 실행 시작: {action}", "ok")

            def _runner() -> None:
                for step_act, delay in steps:
                    sub = dict(body)
                    sub["action"] = step_act
                    step_ok, step_msg = self.handle_terminal(sub)
                    if not step_ok:
                        break
                    if delay > 0 and "이미 실행 중" not in step_msg:
                        time.sleep(delay)
                if action in ("preset_drawing_all", "preset_both_arm", "preset_ai_teleop") and not self.bridge_enabled:
                    self.start_bridge(container)

            threading.Thread(target=_runner, daemon=True).start()
            return True, f"프리셋 실행 시작 ({len(steps)}개 터미널)"
        else:
            return False, f"알 수 없는 터미널 명령: {action}"

        self.log(msg, "ok" if ok else "err")
        return ok, msg

    def _publish_rt_speed(self, container: str, speed_mps: float) -> None:
        spd = max(0.010, min(0.150, float(speed_mps)))
        cmd = f"ros2 topic pub -w 0 --times 1 /rt_speed std_msgs/msg/Float64 '{{data: {spd:.4f}}}'"
        self._run_container_oneshot(container, cmd, f"펜 속도({spd*1000:.0f}mm/s)", 4)

    def _draw_3d(self, body: dict, container: str, z: float) -> tuple[bool, str]:
        """3D 도형: 점마다 다른 Z를 가진 획 목록을 검증하고 전송한다. (제외 구역은 적용하지 않는다.)"""
        strokes3d = body.get("strokes3d")
        if not strokes3d:
            return False, "그릴 3D 경로가 없습니다."
        fd, tmp_json = tempfile.mkstemp(prefix="omx_twin_shape3d_", suffix=".json")
        with os.fdopen(fd, "w", encoding="utf-8") as f:
            json.dump({"strokes3d": strokes3d}, f)
        try:
            try:
                loaded = load_strokes3d(tmp_json)
            except (ValueError, KeyError, TypeError) as exc:
                return False, f"3D 경로 오류: {exc}"
            pts_xyz = strokes3d_to_pose_xyz(loaded)
            ok, errors = validate_points(pts_xyz, DEFAULT_BOUNDS)
            if not ok:
                msg = "실행 차단: " + " / ".join(errors)
                self.log(msg, "err")
                return False, msg
            if not self._sync_scripts(container):
                return False, f"컨테이너({container})에 연결할 수 없습니다."
            remote_json = f"{REMOTE_STUDIO_DIR}/active_shape3d.json"
            subprocess.run(["docker", "cp", tmp_json, f"{container}:{remote_json}"], check=True, timeout=8)
        except subprocess.SubprocessError:
            return False, f"컨테이너({container})로 파일을 보내지 못했습니다."
        finally:
            if os.path.exists(tmp_json):
                os.remove(tmp_json)
        speed_mps = float(body.get("speed_mps", 0.045))
        spd_cmd = f"ros2 topic pub -w 0 --times 1 /rt_speed std_msgs/msg/Float64 '{{data: {max(0.010, min(0.150, speed_mps)):.4f}}}' >/dev/null 2>&1 || true; "
        cmd = f"{spd_cmd}python3 {REMOTE_STUDIO_DIR}/shape_publisher.py --shape custom_3d --json-file {shlex.quote(remote_json)} --auto-start"
        n = sum(len(s) for s in loaded)
        threading.Thread(target=self._run_container_oneshot,
                         args=(container, cmd, f"3D 도형 전송({len(loaded)}구간)"), daemon=True).start()
        self.log(f"3D 도형 전송 요청: {len(loaded)}구간, {n}점", "ok")
        return True, f"3D 도형 전송 시작 ({len(loaded)}구간, {n}점)"

    def stop_drawing_controllers(self, container: str = "open_manipulator") -> None:
        """Stop only Pen Drawing controller nodes (keep shared Zenoh & OMX-F driver alive)."""
        subprocess.run(
            ["docker", "exec", container, "pkill", "-INT", "-f", "omx_rt_bridge_node|omx_rt_ctrl|omx_trajectory_controller_node|shape_publisher"],
            capture_output=True,
            check=False,
        )

    def handle_draw(self, body: dict) -> tuple[bool, str]:
        if self.on_take_control:
            try:
                self.on_take_control("pen_drawing")
            except Exception:
                pass
        shape = str(body.get("shape", "circle"))
        cx = float(body.get("cx", 0.18))
        cy = float(body.get("cy", 0.0))
        radius = float(body.get("radius", 0.04))
        z = float(body.get("z", 0.025))
        points = int(body.get("points", 100))
        rotation = float(body.get("rotation", 0.0))
        sides = int(body.get("sides", 5))
        container = str(body.get("container") or pick_default_container(list_running_containers()) or "open_manipulator")
        custom_strokes = body.get("strokes")
        exclude_rects = body.get("exclude_rects") or []

        tmp_json: str | None = None
        if shape == "custom_3d":
            return self._draw_3d(body, container, z)
        try:
            if shape in ("freehand", "custom_json"):
                if not custom_strokes:
                    return False, "그릴 자유 곡선/JSON 좌표가 없습니다."
                fd, tmp_json = tempfile.mkstemp(prefix="omx_twin_shape_", suffix=".json")
                with os.fdopen(fd, "w", encoding="utf-8") as f:
                    json.dump({"strokes": custom_strokes, "z": z}, f)
                strokes = generate_strokes_xy("custom_json", num_points=points, custom_json_path=tmp_json, exclude_rects=exclude_rects)
            else:
                strokes = generate_strokes_xy(
                    shape, cx=cx, cy=cy, radius=radius, num_points=points,
                    rotation_deg=rotation, sides=sides, exclude_rects=exclude_rects,
                )
        except Exception as exc:
            if tmp_json and os.path.exists(tmp_json):
                os.remove(tmp_json)
            return False, f"도형 생성 오류: {exc}"

        pts_xyz = strokes_to_pose_xyz(strokes, z)
        ok, errors = validate_points(pts_xyz, DEFAULT_BOUNDS)
        if not ok:
            if tmp_json and os.path.exists(tmp_json):
                os.remove(tmp_json)
            msg = "실행 차단: " + " / ".join(errors)
            self.log(msg, "err")
            return False, msg

        if not self._sync_scripts(container):
            if tmp_json and os.path.exists(tmp_json):
                os.remove(tmp_json)
            return False, f"컨테이너({container})에 연결할 수 없습니다."

        speed_mps = float(body.get("speed_mps", 0.045))
        spd_prefix = f"ros2 topic pub -w 0 --times 1 /rt_speed std_msgs/msg/Float64 '{{data: {max(0.010, min(0.150, speed_mps)):.4f}}}' >/dev/null 2>&1 || true; "
        excl_flag = f" --exclude-rects {shlex.quote(json.dumps(exclude_rects))}" if exclude_rects else ""
        if tmp_json:
            remote_json = f"{REMOTE_STUDIO_DIR}/active_shape.json"
            try:
                subprocess.run(["docker", "cp", tmp_json, f"{container}:{remote_json}"], check=True, timeout=8)
            finally:
                if os.path.exists(tmp_json):
                    os.remove(tmp_json)
            cmd = (
                f"{spd_prefix}python3 {REMOTE_STUDIO_DIR}/shape_publisher.py "
                f"--shape custom_json --json-file {shlex.quote(remote_json)} "
                f"--z {z} --points {points}{excl_flag} --auto-start"
            )
        else:
            cmd = (
                f"{spd_prefix}python3 {REMOTE_STUDIO_DIR}/shape_publisher.py "
                f"--shape {shlex.quote(shape)} --cx {cx} --cy {cy} --radius {radius} "
                f"--z {z} --points {points} --rotation {rotation} --sides {sides}{excl_flag} --auto-start"
            )

        draw_pts_count = sum(len(s) for s in strokes)
        threading.Thread(
            target=self._run_container_oneshot,
            args=(container, cmd, f"도형 전송({shape}, {len(strokes)}구간)"),
            daemon=True,
        ).start()
        self.log(f"도형 전송 요청: {shape} ({len(strokes)}구간, {draw_pts_count}점, Z={z:.3f}m)", "ok")
        return True, f"{shape} 전송 시작 ({len(strokes)}구간, {draw_pts_count}점)"

    def handle_trail(self, body: dict) -> tuple[bool, str]:
        action = str(body.get("action", ""))
        container = str(body.get("container") or pick_default_container(list_running_containers()) or "open_manipulator")
        if action == "clear":
            threading.Thread(
                target=self._run_container_oneshot,
                args=(container, "ros2 topic pub -w 1 --times 1 /pen_trail/clear std_msgs/msg/Empty '{}'", "RViz 궤적 지우기", 6),
                daemon=True,
            ).start()
            return True, "3D 궤적 지우기 완료"
        if action == "color":
            color = str(body.get("color", "cyan"))
            threading.Thread(
                target=self._run_container_oneshot,
                args=(container, f"ros2 topic pub -w 1 --times 1 /pen_trail/color std_msgs/msg/String '{{data: \"{color}\"}}'", f"RViz 색상({color})", 6),
                daemon=True,
            ).start()
            return True, f"색상 변경: {color}"
        if action == "width":
            width_m = max(0.0005, min(0.02, float(body.get("width", 0.0025))))
            threading.Thread(
                target=self._run_container_oneshot,
                args=(container, f"ros2 topic pub -w 1 --times 1 /pen_trail/width std_msgs/msg/Float64 '{{data: {width_m}}}'", f"RViz 두께({width_m*1000:.1f}mm)", 6),
                daemon=True,
            ).start()
            return True, f"펜 두께 변경: {width_m * 1000:.1f}mm"
        if action == "always_draw":
            on = "true" if body.get("enabled") else "false"
            threading.Thread(
                target=self._run_container_oneshot,
                args=(container, f"ros2 topic pub -w 1 --times 1 /pen_trail/always_draw std_msgs/msg/Bool '{{data: {on}}}'", f"공중 궁적({on})", 6),
                daemon=True,
            ).start()
            return True, f"공중 궁적 남기기: {on}"
        return False, "지원하지 않는 trail 액션"

    def handle_quick_action(self, body: dict) -> tuple[bool, str]:
        action = str(body.get("action", ""))
        if action == "usb":
            res = subprocess.run(["ls", "-l", "/dev/serial/by-id/"], capture_output=True, text=True, check=False)
            out = (res.stdout or res.stderr).strip() or "(연결된 시리얼 없음)"
            self.log(f"[팔 USB 확인]\n{out}", "info")
            return True, out
        if action == "cameras":
            res = subprocess.run(["ls", "-l", "/dev/v4l/by-id/"], capture_output=True, text=True, check=False)
            out = (res.stdout or res.stderr).strip() or "(연결된 카메라 없음)"
            self.log(f"[카메라 확인]\n{out}", "info")
            return True, out

        if action in ("pid_stock", "pid_tuned"):
            container = str(body.get("container") or pick_default_container(list_running_containers()) or "open_manipulator")
            xacro = "/root/ros2_ws/src/open_manipulator/open_manipulator_description/ros2_control/omx_f.ros2_control.xacro"
            # Preserve immutable stock backup (.bak.stock) before any modification
            ensure_bak = (
                f'if [ ! -f "{xacro}.bak.stock" ]; then '
                f'if [ -f "{xacro}.bak" ]; then cp -p "{xacro}.bak" "{xacro}.bak.stock"; '
                f'else cp -p "{xacro}" "{xacro}.bak.stock"; fi; fi; '
                f'[ ! -f "{xacro}.bak" ] && cp -p "{xacro}.bak.stock" "{xacro}.bak"; '
            )
            if action == "pid_stock":
                sh_cmd = (
                    ensure_bak
                    + f'if [ -f "{xacro}.bak.stock" ]; then cp "{xacro}.bak.stock" "{xacro}"; '
                    f'else sed -i -E '
                    f'-e "s|(<param name=\\"Position P Gain\\">)[0-9]+(</param>)|\\11000\\2|g" '
                    f'-e "s|(<param name=\\"Position I Gain\\">)[0-9]+(</param>)|\\11000\\2|g" '
                    f'-e "s|(<param name=\\"Position D Gain\\">)[0-9]+(</param>)|\\11200\\2|g" '
                    f'-e "s|(<param name=\\"Profile Velocity\\">)[0-9]+(</param>)|\\150\\2|g" '
                    f'-e "s|(<param name=\\"Profile Acceleration\\">)[0-9]+(</param>)|\\125\\2|g" '
                    f'"{xacro}"; fi; '
                    f'grep -E "Position [PID] Gain|Profile (Velocity|Acceleration)" "{xacro}" | head -n 5'
                )
                label = "초기 순정 PID (P=1000, I=1000, D=1200, Profile=50/25)"
            else:
                sh_cmd = (
                    ensure_bak
                    + f'sed -i -E '
                    f'-e "s|(<param name=\\"Position P Gain\\">)[0-9]+(</param>)|\\1950\\2|g" '
                    f'-e "s|(<param name=\\"Position I Gain\\">)[0-9]+(</param>)|\\1220\\2|g" '
                    f'-e "s|(<param name=\\"Position D Gain\\">)[0-9]+(</param>)|\\1420\\2|g" '
                    f'-e "s|(<param name=\\"Profile Velocity\\">)[0-9]+(</param>)|\\170\\2|g" '
                    f'-e "s|(<param name=\\"Profile Acceleration\\">)[0-9]+(</param>)|\\135\\2|g" '
                    f'"{xacro}"; '
                    f'grep -E "Position [PID] Gain|Profile (Velocity|Acceleration)" "{xacro}" | head -n 5'
                )
                label = "흔들림 개선 PID (P=950, I=220, D=420, Profile=70/35)"
            res = subprocess.run(
                ["docker", "exec", container, "bash", "-c", sh_cmd],
                capture_output=True,
                text=True,
                timeout=8,
                check=False,
            )
            verify_out = (res.stdout or "").strip()
            expected_tokens = (
                (">1000<", ">1200<", ">50<", ">25<")
                if action == "pid_stock"
                else (">950<", ">220<", ">420<", ">70<", ">35<")
            )
            ok = res.returncode == 0 and all(tok in verify_out for tok in expected_tokens)
            msg = (
                f"{label} 적용 및 확인 완료! (T1 또는 리더+팔로워를 다시 켜면 반영됩니다)"
                if ok
                else f"PID 변경 검증 실패: {(res.stderr or verify_out).strip()}"
            )
            self.log(msg, "ok" if ok else "err")
            return ok, msg

        cmd_map = {
            "joint_states": ("현재 각도 읽기", "ros2 topic echo /joint_states --once"),
            "origin": (
                "원점 이동 (0°, 5초)",
                'ros2 action send_goal /arm_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory "{trajectory: {joint_names: [joint1, joint2, joint3, joint4, joint5], points: [{positions: [0.0, 0.0, 0.0, 0.0, 0.0], time_from_start: {sec: 5, nanosec: 0}}]}}"',
            ),
            "draw_home": (
                "드로잉 홈 자세 (4초)",
                'ros2 action send_goal /arm_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory "{trajectory: {joint_names: [joint1, joint2, joint3, joint4, joint5], points: [{positions: [0.0, -0.45, 0.35, 1.40, 0.0], time_from_start: {sec: 4, nanosec: 0}}]}}"',
            ),
            "folded": (
                "접힌 자세 (6초)",
                'ros2 action send_goal /arm_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory "{trajectory: {joint_names: [joint1, joint2, joint3, joint4, joint5], points: [{positions: [0.0, -1.57, 1.57, 1.57, 0.0], time_from_start: {sec: 6, nanosec: 0}}]}}"',
            ),
            "lecture_home": (
                "강의 기본 자세 (6초)",
                'ros2 action send_goal /arm_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory "{trajectory: {joint_names: [joint1, joint2, joint3, joint4, joint5], points: [{positions: [0.0, -0.524, 0.524, 1.57, 0.0], time_from_start: {sec: 6, nanosec: 0}}]}}"',
            ),
            "grip_open": (
                "집게 열기 (0.9)",
                'ros2 action send_goal /gripper_controller/gripper_cmd control_msgs/action/GripperCommand "{command: {position: 0.9, max_effort: 2.0}}"',
            ),
            "grip_close": (
                "집게 닫기 (0.05)",
                'ros2 action send_goal /gripper_controller/gripper_cmd control_msgs/action/GripperCommand "{command: {position: 0.05, max_effort: 2.0}}"',
            ),
        }
        if action not in cmd_map:
            return False, f"알 수 없는 명령: {action}"
        label, cmd = cmd_map[action]
        threading.Thread(
            target=self._run_container_oneshot,
            args=("open_manipulator", cmd, label, 20),
            daemon=True,
        ).start()
        return True, f"[{label}] 전송됨"

    def handle_estop(self, body: dict) -> tuple[bool, str]:
        container = str(body.get("container") or pick_default_container(list_running_containers()) or "open_manipulator")
        # Also stop native ROS teleop if active
        if self.ros_getter:
            ros = self.ros_getter()
            if ros:
                try:
                    ros.control("stop", None)
                except Exception:
                    pass
        # First signal soft E-Stop to Rust RT bridge (non-blocking -w 0 --times 1) and kill drawing/teleop controllers
        def _stop_async() -> None:
            subprocess.run(
                [
                    "docker", "exec", container, "bash", "-c",
                    f'export ROS_DOMAIN_ID={UNIFIED_ROS_DOMAIN} RMW_IMPLEMENTATION=rmw_zenoh_cpp; '
                    'source /opt/ros/"${ROS_DISTRO:-jazzy}"/setup.bash 2>/dev/null || true; '
                    'timeout 1.5 ros2 topic pub -w 0 --times 1 /rt_estop std_msgs/msg/Bool "{data: true}" >/dev/null 2>&1 || true',
                ],
                capture_output=True,
                text=True,
                timeout=3,
                check=False,
            )
            pattern = "omx_trajectory_controller_node|omx_rt_bridge_node|omx_rt_ctrl|shape_detector_node|shape_publisher|omx_drawing|omx_l_leader"
            subprocess.run(
                ["docker", "exec", container, "pkill", "-INT", "-f", pattern],
                capture_output=True,
                text=True,
                timeout=3,
                check=False,
            )

        threading.Thread(target=_stop_async, daemon=True).start()
        msg = "[E-STOP] 드로잉/궤적 제어 즉시 중단 요청 완료 ('정지 해제'를 누르면 복구됩니다)"
        self.log(msg, "warn")
        return True, msg

    def handle_resume(self, body: dict) -> tuple[bool, str]:
        container = str(body.get("container") or pick_default_container(list_running_containers()) or "open_manipulator")
        drawing_height = float(body.get("drawing_height", 0.025))
        use_rust = bool(body.get("use_rust_ctrl", True))
        mock = bool(body.get("mock", True))
        control_hz = int(body.get("control_hz", 250))
        # Ensure no stale trajectory controller remains before starting a fresh background instance
        subprocess.run(
            ["docker", "exec", container, "pkill", "-INT", "-f", "omx_trajectory_controller_node|omx_rt_bridge_node|omx_rt_ctrl|shape_publisher"],
            capture_output=True,
            text=True,
            check=False,
        )
        time.sleep(0.3)
        if use_rust:
            if not self._sync_scripts(container):
                return False, "omx_rt_bridge_node.py 동기화 실패"
            ok_bin, bin_or_err = self._ensure_rust_binary(container)
            if not ok_bin:
                return False, bin_or_err
            mock_flag = "true" if mock else "false"
            bg_cmd = (
                f'export ROS_DOMAIN_ID={UNIFIED_ROS_DOMAIN} RMW_IMPLEMENTATION=rmw_zenoh_cpp; '
                'source /opt/ros/"${ROS_DISTRO:-jazzy}"/setup.bash 2>/dev/null || true; '
                "source ~/ros2_ws/install/setup.bash 2>/dev/null || true; "
                f"nohup python3 {REMOTE_STUDIO_DIR}/omx_rt_bridge_node.py --ros-args "
                f"-p trajectory_topic:=/drawing_trajectory -p drawing_z:={drawing_height} "
                f"-p control_hz:={control_hz} -p mock_hardware:={mock_flag} "
                f"-p rust_bin:={shlex.quote(bin_or_err)} "
                ">/tmp/omx_t3_resume.log 2>&1 &"
            )
            label = f"Rust 실시간 컨트롤러({control_hz}Hz PID-MPC)"
        else:
            bg_cmd = (
                f'export ROS_DOMAIN_ID={UNIFIED_ROS_DOMAIN} RMW_IMPLEMENTATION=rmw_zenoh_cpp; '
                'source /opt/ros/"${ROS_DISTRO:-jazzy}"/setup.bash 2>/dev/null || true; '
                "source ~/ros2_ws/install/setup.bash 2>/dev/null || true; "
                "nohup ros2 run open_manipulator_playground omx_trajectory_controller_node.py --ros-args "
                f"-p trajectory_topic:=/drawing_trajectory -p drawing_z:={drawing_height} "
                "-p approach_duration:=2.0 -p home_duration:=4.0 -p joint5_angle:=90.0 "
                "-p drawing_segment_dur:=0.09 -p resample_step:=0.002 "
                ">/tmp/omx_t3_resume.log 2>&1 &"
            )
            label = "기존 드로잉 컨트롤러(T3)"
        res = subprocess.run(
            ["docker", "exec", container, "bash", "-ic", bg_cmd],
            capture_output=True,
            text=True,
            check=False,
        )
        ok = res.returncode == 0
        msg = f"정지 해제 완료 — {label} 재가동됨" if ok else f"재가동 실패: {(res.stderr or res.stdout).strip()}"
        self.log(msg, "ok" if ok else "err")
        return ok, msg
