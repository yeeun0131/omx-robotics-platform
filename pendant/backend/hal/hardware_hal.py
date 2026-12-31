"""Hardware Abstraction Layer (HAL) for ROBOTIS OMX-F.

Provides:
  - VirtualBackend: zero-dependency in-memory robot simulator
  - RealRosDockerBackend: connects to existing `open_manipulator` Docker ROS 2 Jazzy container
  - read_direct_dxl_pose(): one-shot read-only OpenRB-150 angle sync reusing twin_drawing/dxl.py
"""

from __future__ import annotations

import glob
import json
import math
import shlex
import shutil
import struct
import subprocess
import sys
import threading
import time
from pathlib import Path
from typing import Callable, List, Optional, Sequence, Tuple

from ..motion.kinematics import GRIPPER_LIMIT_DEG, JOINT_NAMES, clamp, clamp_joints_deg

OMX_ROOT = Path(__file__).resolve().parents[3]
TWIN_DIR = OMX_ROOT / "twin_drawing"
ARMS_OMX_F_IDS = list(range(11, 17))
PRESENT_POSITION = (132, 4)

_INLINE_ROS_BRIDGE = r"""
import base64, json, math, os, select, sys, threading, time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

ARM = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5']
GRIP = 'gripper_joint_1'

class PendantBridge(Node):
    def __init__(self):
        super().__init__('omx_pendant_bridge')
        self.last_emit = 0.0
        self.create_subscription(JointState, '/joint_states', self.on_js, qos_profile_sensor_data)
        self.arm_pub = self.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', 10)
        self.grip_pub = self.create_publisher(JointTrajectory, '/gripper_controller/joint_trajectory', 10)
        self.leader_pub = self.create_publisher(JointTrajectory, '/leader/joint_trajectory', 10)
        self.cam_pub = self.create_publisher(CompressedImage, '/camera1/image_raw/compressed', 10)

    def on_js(self, msg):
        now = time.monotonic()
        if now - self.last_emit < 0.032:
            return
        got = dict(zip(msg.name, msg.position))
        if not all(j in got for j in ARM):
            return
        q = [round(math.degrees(float(got[j])), 3) for j in ARM]
        grip = round(math.degrees(float(got.get(GRIP, 0.78))), 3)
        self.last_emit = now
        sys.stdout.write(json.dumps({'q_deg': q, 'grip_deg': grip}) + '\n')
        sys.stdout.flush()

    def send_cmd(self, data):
        cam_b64 = data.get('cam_jpeg_b64')
        if cam_b64:
            cmsg = CompressedImage()
            cmsg.header.stamp = self.get_clock().now().to_msg()
            cmsg.header.frame_id = 'camera1'
            cmsg.format = 'jpeg'
            cmsg.data = base64.b64decode(cam_b64)
            self.cam_pub.publish(cmsg)
            return
        q_deg = data.get('q_deg')
        grip_deg = data.get('grip_deg')
        dur = max(0.05, float(data.get('duration_s', 0.08)))
        sec = int(dur)
        nsec = int((dur - sec) * 1_000_000_000)

        # Target topic selection ("auto" | "leader" | "arm" | "both") to avoid duplicate preemption
        traj_target = os.environ.get('OMX_TRAJ_TARGET', 'auto').strip().lower()
        if traj_target == 'leader':
            pub_arm, pub_leader = False, True
        elif traj_target == 'arm':
            pub_arm, pub_leader = True, False
        elif traj_target == 'both':
            pub_arm, pub_leader = True, True
        else:
            leader_subs = self.leader_pub.get_subscription_count()
            arm_subs = self.arm_pub.get_subscription_count()
            if leader_subs > 0 and arm_subs == 0:
                pub_arm, pub_leader = False, True
            elif arm_subs > 0 and leader_subs == 0:
                pub_arm, pub_leader = True, False
            elif leader_subs > 0:
                pub_arm, pub_leader = False, True
            else:
                pub_arm, pub_leader = True, True

        # Combined 6-joint trajectory for omx_f_follower_ai (/leader/joint_trajectory)
        if pub_leader:
            names = []
            pos = []
            if q_deg and len(q_deg) == 5:
                names.extend(ARM)
                pos.extend(math.radians(float(v)) for v in q_deg)
            if grip_deg is not None:
                names.append(GRIP)
                pos.append(math.radians(float(grip_deg)))
            if names:
                lmsg = JointTrajectory()
                lmsg.joint_names = names
                lpt = JointTrajectoryPoint()
                lpt.positions = pos
                lpt.time_from_start.sec = sec
                lpt.time_from_start.nanosec = max(50_000_000, nsec) if sec == 0 else nsec
                lmsg.points.append(lpt)
                self.leader_pub.publish(lmsg)

        # 5-joint arm trajectory for omx_f.launch.py (/arm_controller/joint_trajectory)
        if pub_arm and q_deg and len(q_deg) == 5:
            amsg = JointTrajectory()
            amsg.joint_names = list(ARM)
            apt = JointTrajectoryPoint()
            apt.positions = [math.radians(float(v)) for v in q_deg]
            apt.time_from_start.sec = sec
            apt.time_from_start.nanosec = max(50_000_000, nsec) if sec == 0 else nsec
            amsg.points.append(apt)
            self.arm_pub.publish(amsg)

        if grip_deg is not None:
            gmsg = JointTrajectory()
            gmsg.joint_names = [GRIP]
            gpt = JointTrajectoryPoint()
            gpt.positions = [math.radians(float(grip_deg))]
            gpt.time_from_start.sec = max(0, sec)
            gpt.time_from_start.nanosec = max(50_000_000, nsec)
            gmsg.points.append(gpt)
            self.grip_pub.publish(gmsg)

def main():
    rclpy.init()
    node = PendantBridge()
    stop = threading.Event()
    def stdin_loop():
        while not stop.is_set():
            r, _, _ = select.select([sys.stdin], [], [], 0.1)
            if not r:
                continue
            line = sys.stdin.readline()
            if not line:
                os._exit(0)
            line = line.strip()
            if not line:
                continue
            try:
                node.send_cmd(json.loads(line))
            except Exception:
                pass
    t = threading.Thread(target=stdin_loop, daemon=True)
    t.start()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        node.destroy_node()
        rclpy.shutdown()

main()
"""


class VirtualBackend:
    """In-memory mock backend for offline laptop/tablet demo and testing."""

    name = "virtual"

    def __init__(self, init_q_deg: Sequence[float], init_grip_deg: float) -> None:
        self._q = clamp_joints_deg(init_q_deg)
        self._grip = clamp(float(init_grip_deg), *GRIPPER_LIMIT_DEG)
        self._lock = threading.Lock()

    def connect(self) -> Tuple[bool, str]:
        return True, "Virtual 시뮬레이터 연결됨"

    def disconnect(self) -> None:
        pass

    def get_state(self) -> Tuple[List[float], float]:
        with self._lock:
            return list(self._q), float(self._grip)

    def send_command(self, q_deg: Sequence[float], grip_deg: float, duration_s: float = 0.05) -> None:
        with self._lock:
            self._q = clamp_joints_deg(q_deg)
            self._grip = clamp(float(grip_deg), *GRIPPER_LIMIT_DEG)

    def is_connected(self) -> bool:
        return True


class RealRosDockerBackend:
    """Bridges into existing `open_manipulator` Docker ROS 2 Jazzy container."""

    name = "real_ros_docker"

    def __init__(
        self,
        container: str = "open_manipulator",
        on_feedback: Optional[Callable[[List[float], float], None]] = None,
    ) -> None:
        self.container = container
        self.on_feedback = on_feedback
        self._proc: Optional[subprocess.Popen] = None
        self._reader: Optional[threading.Thread] = None
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._q: Optional[List[float]] = None
        self._grip: float = 45.0
        self._last_rx = 0.0

    def _container_running(self) -> bool:
        if not shutil.which("docker"):
            return False
        try:
            res = subprocess.run(
                ["docker", "ps", "--format", "{{.Names}}"],
                capture_output=True,
                text=True,
                timeout=3,
                check=False,
            )
            if res.returncode != 0:
                return False
            names = [line.strip() for line in res.stdout.splitlines() if line.strip()]
            return self.container in names
        except Exception:
            return False

    def connect(self, timeout_s: float = 5.0) -> Tuple[bool, str]:
        self.disconnect()
        if not self._container_running():
            return (
                False,
                "실물 모드를 켜려면 먼저 open_manipulator ROS 2 드라이버 컨테이너가 실행 중이어야 합니다.",
            )
        setup = (
            'source /opt/ros/"${ROS_DISTRO:-jazzy}"/setup.bash 2>/dev/null || true; '
            "source ~/ros2_ws/install/setup.bash 2>/dev/null || true; "
            "export ROS_DOMAIN_ID=${OMX_ROS_DOMAIN_ID:-38}; "
            "export RMW_IMPLEMENTATION=rmw_zenoh_cpp; "
            "python3 -u -c " + shlex.quote(_INLINE_ROS_BRIDGE)
        )
        try:
            self._stop.clear()
            self._proc = subprocess.Popen(
                ["docker", "exec", "-i", self.container, "bash", "-c", setup],
                stdin=subprocess.PIPE,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                text=True,
                bufsize=1,
            )
        except Exception as exc:
            return False, f"Docker ROS 브리지 실행 실패: {exc}"

        self._reader = threading.Thread(target=self._read_loop, daemon=True)
        self._reader.start()

        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            with self._lock:
                if self._q is not None:
                    return True, f"실물 OMX-F ROS 2 ({self.container}) 연결됨"
            if self._proc.poll() is not None:
                break
            time.sleep(0.05)

        self.disconnect()
        return (
            False,
            "실물 모드를 켜려면 먼저 open_manipulator ROS 2 드라이버 컨테이너에서 /joint_states 가 발행 중이어야 합니다.",
        )

    def _read_loop(self) -> None:
        proc = self._proc
        if not proc or not proc.stdout:
            return
        try:
            for line in proc.stdout:
                if self._stop.is_set():
                    break
                line = line.strip()
                if not line.startswith("{"):
                    continue
                try:
                    data = json.loads(line)
                    q = [float(v) for v in data["q_deg"]]
                    grip = float(data.get("grip_deg", 45.0))
                except (KeyError, ValueError, TypeError):
                    continue
                with self._lock:
                    self._q = q
                    self._grip = grip
                    self._last_rx = time.monotonic()
                if self.on_feedback:
                    self.on_feedback(q, grip)
        except Exception:
            pass

    def disconnect(self) -> None:
        self._stop.set()
        proc = self._proc
        self._proc = None
        if proc and proc.poll() is None:
            try:
                proc.terminate()
                proc.wait(timeout=1.5)
            except Exception:
                try:
                    proc.kill()
                except Exception:
                    pass
        with self._lock:
            self._q = None
            self._last_rx = 0.0

    def send_camera_jpeg(self, jpeg_bytes: bytes) -> None:
        proc = self._proc
        if not proc or proc.poll() is not None or not proc.stdin:
            return
        import base64
        payload = json.dumps({"cam_jpeg_b64": base64.b64encode(jpeg_bytes).decode("ascii")})
        try:
            proc.stdin.write(payload + "\n")
            proc.stdin.flush()
        except Exception:
            pass

    def get_state(self) -> Optional[Tuple[List[float], float]]:
        with self._lock:
            if self._q is None:
                return None
            return list(self._q), float(self._grip)

    def send_command(self, q_deg: Sequence[float], grip_deg: float, duration_s: float = 0.05) -> None:
        proc = self._proc
        if not proc or proc.poll() is not None or not proc.stdin:
            return
        payload = json.dumps({
            "q_deg": [round(float(v), 3) for v in q_deg],
            "grip_deg": round(float(grip_deg), 3),
            "duration_s": round(float(duration_s), 3),
        })
        try:
            proc.stdin.write(payload + "\n")
            proc.stdin.flush()
        except OSError:
            pass

    def is_connected(self) -> bool:
        with self._lock:
            return (
                self._proc is not None
                and self._proc.poll() is None
                and (time.monotonic() - self._last_rx) < 1.5
            )

    def set_arm_controller_active(self, active: bool) -> bool:
        """Activate or deactivate arm_controller in ros2_control for true hardware E-STOP."""
        if not self._container_running():
            return False
        state = "active" if active else "inactive"
        cmd = (
            'source /opt/ros/"${ROS_DISTRO:-jazzy}"/setup.bash 2>/dev/null || true; '
            "export ROS_DOMAIN_ID=${OMX_ROS_DOMAIN_ID:-38}; "
            "export RMW_IMPLEMENTATION=rmw_zenoh_cpp; "
            f"ros2 control set_controller_state arm_controller {state}"
        )
        try:
            res = subprocess.run(
                ["docker", "exec", self.container, "bash", "-c", cmd],
                capture_output=True,
                text=True,
                timeout=4.0,
                check=False,
            )
            return res.returncode == 0
        except Exception:
            return False


def find_openrb_ports(pattern: str = "/dev/serial/by-id/*OpenRB-150*") -> List[str]:
    return sorted(glob.glob(pattern))


def read_direct_dxl_pose(pattern: str = "/dev/serial/by-id/*OpenRB-150*") -> Tuple[Optional[Tuple[List[float], float]], str]:
    """Read-only one-shot DYNAMIXEL Protocol 2.0 sync read reusing twin_drawing/dxl.py."""
    ports = find_openrb_ports(pattern)
    if not ports:
        return None, "연결된 OpenRB-150 시리얼 포트가 없습니다."

    twin_str = str(TWIN_DIR)
    if twin_str not in sys.path:
        sys.path.insert(0, twin_str)
    try:
        from dxl import Bus  # type: ignore
    except Exception as exc:
        return None, f"dxl.py 로드 실패: {exc}"

    last_err = "OMX-F 모터를 찾을 수 없습니다."
    for port in ports:
        bus = None
        try:
            bus = Bus(port)
            data = bus.sync_read(ARMS_OMX_F_IDS, *PRESENT_POSITION, timeout=0.06)
            if len(data) < 5:
                last_err = f"{port}: 응답한 모터가 부족합니다 ({len(data)}/6)."
                continue
            def _deg(raw: bytes) -> float:
                val = struct.unpack("<i", raw)[0]
                return round(((val - 2048) * 360.0 / 4096.0 + 180.0) % 360.0 - 180.0, 2)
            q_deg = [_deg(data[mid]) for mid in ARMS_OMX_F_IDS[:5]]
            grip_deg = _deg(data[16]) if 16 in data else 45.0
            grip_deg = clamp(grip_deg, *GRIPPER_LIMIT_DEG)
            return (q_deg, grip_deg), f"{port} 직접 교시 각도 읽기 성공"
        except OSError as exc:
            last_err = f"{port} 포트 열기 실패 (다른 프로그램 점유 여부 확인): {exc.strerror or exc}"
        finally:
            if bus is not None:
                try:
                    bus.close()
                except Exception:
                    pass
    return None, last_err


def joint_names() -> Tuple[str, ...]:
    return JOINT_NAMES
