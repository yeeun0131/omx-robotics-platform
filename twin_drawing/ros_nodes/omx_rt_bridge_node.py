#!/usr/bin/env python3
"""ROS 2 Bridge + DYNAMIXEL RAM Soft-Gain Node for the Rust Real-Time Controller (`omx_rt_ctrl`).

Drop-in compatible with `omx_trajectory_controller_node.py`:
- Subscribes: `/drawing_trajectory` (PoseArray), `/joint_states` (JointState),
              `/start_drawing` (Bool), `/rt_estop` (Bool)
- Publishes : `/arm_controller/joint_trajectory` (JointTrajectory),
              `/gripper_controller/joint_trajectory` (JointTrajectory),
              `/pen_down` (Bool), `/drawing_status` (Bool),
              `/cyclo_joint_states` (JointState), `/rt_telemetry` (String JSON)
- Service   : `dynamixel_hardware_interface/set_dxl_data` (`SetDataToDxl`)
              for smooth RAM soft-gain scheduling (automatically abstracted in Mock mode).
"""

from __future__ import annotations

import json
import math
import os
import socket
import subprocess
import time
from pathlib import Path

import rclpy
from control_msgs.action import GripperCommand
from geometry_msgs.msg import PoseArray
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float64, String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

try:
    from dynamixel_interfaces.srv import SetDataToDxl
    HAS_DXL_SRV = True
except ImportError:
    SetDataToDxl = None
    HAS_DXL_SRV = False

ARM_JOINTS = ["joint1", "joint2", "joint3", "joint4", "joint5"]
ARM_DXL_IDS = [11, 12, 13, 14, 15]
GRIPPER_DXL_ID = 16


class OmxRtBridgeNode(Node):
    def __init__(self) -> None:
        super().__init__("omx_rt_bridge_node")

        self.declare_parameter("trajectory_topic", "/drawing_trajectory")
        self.declare_parameter("drawing_z", 0.025)
        self.declare_parameter("control_hz", 250)
        self.declare_parameter("mock_hardware", True)
        self.declare_parameter("rust_bin", "/tmp/omx_rt_ctrl/target/release/omx_rt_ctrl")
        self.declare_parameter("rx_port", 18701)
        self.declare_parameter("tx_port", 18702)
        self.declare_parameter("dxl_service_name", "dynamixel_hardware_interface/set_dxl_data")
        self.declare_parameter("trajectory_target", "auto")  # "auto" | "arm" | "leader" | "both"

        self.drawing_z = float(self.get_parameter("drawing_z").value)
        self.control_hz = int(self.get_parameter("control_hz").value)
        self.mock_hardware = bool(self.get_parameter("mock_hardware").value)
        self.rust_bin = str(self.get_parameter("rust_bin").value)
        self.rx_port = int(self.get_parameter("rx_port").value)
        self.tx_port = int(self.get_parameter("tx_port").value)
        self.dxl_srv_name = str(self.get_parameter("dxl_service_name").value)
        self.trajectory_target = str(self.get_parameter("trajectory_target").value).strip().lower()

        # UDP IPC sockets (non-blocking)
        self.udp_tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.udp_rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.udp_rx.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.udp_rx.bind(("127.0.0.1", self.tx_port))
        self.udp_rx.setblocking(False)
        self.rust_addr = ("127.0.0.1", self.rx_port)

        # Start Rust real-time daemon subprocess
        self.rust_proc: subprocess.Popen | None = None
        self._start_rust_daemon()

        # ROS 2 Subscriptions
        self.create_subscription(
            PoseArray,
            str(self.get_parameter("trajectory_topic").value),
            self._on_trajectory,
            10,
        )
        self.create_subscription(
            JointState, "/joint_states", self._on_joint_states, qos_profile_sensor_data
        )
        self.create_subscription(Bool, "/start_drawing", self._on_start_trigger, 10)
        self.create_subscription(Bool, "/rt_estop", self._on_estop, 10)
        self.create_subscription(Float64, "/rt_speed", self._on_speed, 10)

        # ROS 2 Publishers (compatible with both omx_f.launch.py and omx_f_follower_ai.launch.py)
        self.arm_traj_pub = self.create_publisher(
            JointTrajectory, "/arm_controller/joint_trajectory", 10
        )
        self.leader_traj_pub = self.create_publisher(
            JointTrajectory, "/leader/joint_trajectory", 10
        )
        self.gripper_pub = self.create_publisher(
            JointTrajectory, "/gripper_controller/joint_trajectory", 10
        )
        self.gripper_action = ActionClient(self, GripperCommand, "/gripper_controller/gripper_cmd")
        self.pen_pub = self.create_publisher(Bool, "/pen_down", 10)
        self.status_pub = self.create_publisher(Bool, "/drawing_status", 10)
        self.cyclo_js_pub = self.create_publisher(JointState, "/cyclo_joint_states", 10)
        self.telem_pub = self.create_publisher(String, "/rt_telemetry", 10)

        # NOTE: ROBOTIS `dynamixel_hardware_interface`'s `WriteItemBuf()` unconditionally
        # sends `Torque Enable = OFF` before writing ANY item via `SetDataToDxl`!
        # Therefore we NEVER call `SetDataToDxl` while the arm is powered/standing.
        # Soft-gain scheduling is executed live inside the 250 Hz Rust PID-MPC controller.
        self.dxl_client = None
        self.get_logger().info(
            "Soft-Gain scheduling active in 250 Hz Rust controller (torque-safe, no DXL torque-off)"
        )

        # Runtime state
        self.last_pen = False
        self.is_active = False
        self.has_joint_state = False
        self.auto_homed = False
        self.last_gain_state: dict = {"phase": "IDLE", "pos_p": 750, "pos_i": 0, "pos_d": 600}
        self._last_written_ram: dict[tuple[int, str], int] = {}
        # Rate-limited DXL RAM write queue: send at most 1 SetDataToDxl per 50ms
        # so DynamixelHardware::write() (100Hz) never stalls or trips COMM_ERROR!
        self._dxl_write_queue: dict[tuple[int, str], int] = {}
        self.last_telem_emit = 0.0
        self.last_cmd_pub = 0.0
        # Stream 5-point (500 ms horizon) overlapping spline segments at 10 Hz (100 ms step)
        # so real OMX-F motors glide smoothly without fighting internal 50ms profile timing.
        self.cmd_min_interval = 1.0 / 10.0
        self.pending_mission: str | None = None
        self.last_max_vel = 0.0
        self.last_q_meas: list[float] | None = None
        self.last_grip_meas: float = 0.0
        self.target_grip_rad: float | None = None

        # High-frequency UDP drain timer (200 Hz) + auto-home once T1 init finishes
        self.create_timer(0.005, self._poll_rust_udp)
        self.auto_home_timer = self.create_timer(1.0, self._auto_home_once)

        self.get_logger().info(
            f"OMX Rust RT Bridge ready ({self.control_hz} Hz core, mock={self.mock_hardware})"
        )

    def _start_rust_daemon(self) -> None:
        if not Path(self.rust_bin).is_file():
            self.get_logger().error(f"Rust binary not found at {self.rust_bin}")
            return
        cmd = [
            self.rust_bin,
            "--daemon",
            "--hz",
            str(self.control_hz),
            "--rx-port",
            str(self.rx_port),
            "--tx-port",
            str(self.tx_port),
            "--mock" if self.mock_hardware else "--real",
        ]
        self.rust_proc = subprocess.Popen(cmd)
        self.get_logger().info(f"Launched Rust RT daemon PID={self.rust_proc.pid}: {' '.join(cmd)}")

    def _send_udp(self, line: str) -> None:
        try:
            self.udp_tx.sendto((line.strip() + "\n").encode("utf-8"), self.rust_addr)
        except OSError:
            pass

    def _close_gripper_for_pen(self) -> None:
        self.target_grip_rad = 0.05  # closed around stylus pen (0.0=closed, ~1.0=open)
        if self.gripper_action.server_is_ready():
            goal = GripperCommand.Goal()
            goal.command.position = self.target_grip_rad
            goal.command.max_effort = 2.0
            self.gripper_action.send_goal_async(goal)
            self.get_logger().info("GripperCommand sent: close (position=0.05)")
        else:
            # Fallback for legacy topic-based controllers
            msg = JointTrajectory()
            msg.joint_names = ["gripper_joint_1"]
            pt = JointTrajectoryPoint(positions=[self.target_grip_rad])
            pt.time_from_start.nanosec = 400_000_000
            msg.points.append(pt)
            self.gripper_pub.publish(msg)
        # Also close via /leader/joint_trajectory for omx_f_follower_ai (6-joint arm_controller)
        if self.last_q_meas is not None:
            jt6 = JointTrajectory()
            jt6.joint_names = ARM_JOINTS + ["gripper_joint_1"]
            pt6 = JointTrajectoryPoint()
            pt6.positions = list(self.last_q_meas) + [self.target_grip_rad]
            pt6.time_from_start.nanosec = 400_000_000
            jt6.points.append(pt6)
            self.leader_traj_pub.publish(jt6)
            self.get_logger().info("Leader trajectory gripper close sent (0.05 rad)")

    def _on_joint_states(self, msg: JointState) -> None:
        self.cyclo_js_pub.publish(msg)
        pos_map = dict(zip(msg.name, msg.position))
        vel_map = dict(zip(msg.name, msg.velocity)) if len(msg.velocity) == len(msg.name) else {}
        if not all(j in pos_map for j in ARM_JOINTS):
            return
        qs = [float(pos_map[j]) for j in ARM_JOINTS]
        if "gripper_joint_1" in pos_map:
            self.last_grip_meas = float(pos_map["gripper_joint_1"])
        self.has_joint_state = True
        self.last_q_meas = qs
        if all(j in vel_map for j in ARM_JOINTS):
            vs = [float(vel_map[j]) for j in ARM_JOINTS]
            self.last_max_vel = max(abs(v) for v in vs)
            payload = "STATE " + " ".join(f"{x:.6f}" for x in qs + vs)
        else:
            self.last_max_vel = 0.0
            payload = "STATE " + " ".join(f"{x:.6f}" for x in qs)
        self._send_udp(payload)

    def _on_trajectory(self, msg: PoseArray) -> None:
        if not msg.poses:
            return
        strokes: list[list[tuple[float, float, float]]] = []
        cur: list[tuple[float, float, float]] = []
        for p in msg.poses:
            if p.position.z < 0.0:
                if len(cur) >= 2:
                    strokes.append(cur)
                cur = []
            else:
                z = float(p.position.z) if p.position.z > 0.001 else self.drawing_z
                cur.append((float(p.position.x), float(p.position.y), z))
        if len(cur) >= 2:
            strokes.append(cur)

        if not strokes:
            self.get_logger().warn("Received PoseArray with no valid strokes")
            return

        # Format: MISSION x,y,z;x,y,z|x,y,z;x,y,z
        encoded = "|".join(
            ";".join(f"{x:.5f},{y:.5f},{z:.5f}" for x, y, z in st) for st in strokes
        )
        self._close_gripper_for_pen()
        self.is_active = True
        self.last_pen = False
        self.status_pub.publish(Bool(data=True))
        self.pen_pub.publish(Bool(data=False))
        self._send_udp(f"MISSION {encoded}")
        self.get_logger().info(f"Forwarded {len(strokes)} continuous stroke(s) to Rust RT core")

    def _auto_home_once(self) -> None:
        if self.auto_homed or not self.has_joint_state:
            return
        # Wait until T1's initial trajectory finishes moving (arm is stationary)
        if self.last_max_vel > 0.05:
            return
        self.auto_homed = True
        self.auto_home_timer.cancel()
        self.last_pen = False
        self.status_pub.publish(Bool(data=True))
        self.pen_pub.publish(Bool(data=False))
        self._send_udp("HOME")
        self.get_logger().info("Joint states synced & stationary -> moving smoothly to drawing Home pose (5s)")

    def _on_start_trigger(self, msg: Bool) -> None:
        if msg.data and self.pending_mission:
            self._send_udp(f"MISSION {self.pending_mission}")
            self.pending_mission = None

    def _on_speed(self, msg: Float64) -> None:
        spd = max(0.010, min(0.150, float(msg.data)))
        self._send_udp(f"SPEED {spd:.4f}")
        self.get_logger().info(f"Pen draw speed set to {spd * 1000.0:.0f} mm/s")

    def _on_estop(self, msg: Bool) -> None:
        if msg.data:
            self._send_udp("ESTOP")
            self.is_active = False
            self.pen_pub.publish(Bool(data=False))
            self.status_pub.publish(Bool(data=False))
            # Immediately hold current measured joint positions to halt any in-flight full trajectory
            if self.last_q_meas is not None:
                jt = JointTrajectory()
                jt.joint_names = ARM_JOINTS
                pt = JointTrajectoryPoint()
                pt.positions = list(self.last_q_meas)
                pt.time_from_start.nanosec = 100_000_000
                jt.points.append(pt)
                self.arm_traj_pub.publish(jt)

                jt6 = JointTrajectory()
                jt6.joint_names = ARM_JOINTS + ["gripper_joint_1"]
                pt6 = JointTrajectoryPoint()
                pt6.positions = list(self.last_q_meas) + [float(self.last_grip_meas)]
                pt6.time_from_start.nanosec = 100_000_000
                jt6.points.append(pt6)
                self.leader_traj_pub.publish(jt6)
        else:
            self._send_udp("RESUME")

    def _resolve_traj_targets(self) -> tuple[bool, bool]:
        """Return (publish_arm, publish_leader) to avoid duplicate trajectory preemption."""
        if self.trajectory_target == "arm":
            return True, False
        if self.trajectory_target == "leader":
            return False, True
        if self.trajectory_target == "both":
            return True, True
        # "auto": publish only to the topic that currently has an active subscriber
        leader_subs = self.leader_traj_pub.get_subscription_count()
        arm_subs = self.arm_traj_pub.get_subscription_count()
        if leader_subs > 0 and arm_subs == 0:
            return False, True
        if arm_subs > 0 and leader_subs == 0:
            return True, False
        if leader_subs > 0:
            return False, True
        return True, True

    def _publish_full_trajectory_file(self, path: str) -> None:
        try:
            jt = JointTrajectory()
            jt.joint_names = ARM_JOINTS
            jt6 = JointTrajectory()
            jt6.joint_names = ARM_JOINTS + ["gripper_joint_1"]
            grip_val = self.target_grip_rad if self.target_grip_rad is not None else float(self.last_grip_meas)
            rows = []
            with open(path, "r", encoding="utf-8") as f:
                for line in f:
                    vals = line.split()
                    if len(vals) < 6:
                        continue
                    t_sec = float(vals[0])
                    qs = [float(x) for x in vals[1:6]]
                    qds = [float(x) for x in vals[6:11]] if len(vals) >= 11 else None
                    rows.append((t_sec, qs, qds))
            all_have_vel = bool(rows) and all(r[2] is not None for r in rows)
            for t_sec, qs, qds in rows:
                sec_i = int(t_sec)
                nsec_i = int((t_sec - sec_i) * 1e9)

                pt = JointTrajectoryPoint()
                pt.positions = qs
                if all_have_vel and qds is not None:
                    pt.velocities = qds
                pt.time_from_start.sec = sec_i
                pt.time_from_start.nanosec = nsec_i
                jt.points.append(pt)

                pt6 = JointTrajectoryPoint()
                pt6.positions = qs + [grip_val]
                if all_have_vel and qds is not None:
                    pt6.velocities = qds + [0.0]
                pt6.time_from_start.sec = sec_i
                pt6.time_from_start.nanosec = nsec_i
                jt6.points.append(pt6)
            if jt.points:
                # ROS 2 Jazzy JointTrajectoryController rejects non-zero terminal velocities
                if all_have_vel:
                    jt.points[-1].velocities = [0.0] * len(jt.joint_names)
                    jt6.points[-1].velocities = [0.0] * len(jt6.joint_names)
                pub_arm, pub_leader = self._resolve_traj_targets()
                if pub_arm:
                    self.arm_traj_pub.publish(jt)
                if pub_leader:
                    self.leader_traj_pub.publish(jt6)
                target_label = "both" if (pub_arm and pub_leader) else ("arm" if pub_arm else "leader")
                self.get_logger().info(
                    f"Published unbroken full spline trajectory ({len(jt.points)} pts, target={target_label}, vel={all_have_vel})"
                )
        except Exception as exc:
            self.get_logger().error(f"Failed to publish full trajectory {path}: {exc}")

    def _apply_ram_soft_gain(self, vals: list[int], phase: str) -> None:
        pos_p, pos_i, pos_d, ff1, ff2, pvel, pacc, gcur = vals
        self.last_gain_state = {
            "phase": phase,
            "pos_p": pos_p,
            "pos_i": pos_i,
            "pos_d": pos_d,
            "ff1": ff1,
            "ff2": ff2,
            "profile_vel": pvel,
            "profile_acc": pacc,
            "gripper_current": gcur,
            "mode": "open_loop_fulltraj",
        }

    def _poll_rust_udp(self) -> None:
        latest_sync = None
        while True:
            try:
                data, _ = self.udp_rx.recvfrom(65535)
            except BlockingIOError:
                break
            except OSError:
                break
            for raw_line in data.decode("utf-8", errors="ignore").splitlines():
                line = raw_line.strip()
                if not line:
                    continue
                if line.startswith("FULLTRAJ "):
                    self._publish_full_trajectory_file(line[9:].strip())
                elif line.startswith("SYNC "):
                    latest_sync = line[5:]
                elif line.startswith("GAIN "):
                    parts = line[5:].split()
                    if len(parts) >= 9:
                        vals = [int(x) for x in parts[:8]]
                        phase = parts[8]
                        self._apply_ram_soft_gain(vals, phase)
                elif line.startswith("STATUS "):
                    parts = line[7:].split()
                    if len(parts) >= 2:
                        active = parts[0] == "1"
                        pen = parts[1] == "1"
                        self.is_active = active
                        self.pen_pub.publish(Bool(data=pen))
                        self.status_pub.publish(Bool(data=active))
                elif line.startswith("LOG "):
                    self.get_logger().info(f"[RustRT] {line[4:]}")

        if latest_sync is not None:
            now = time.monotonic()
            parts = latest_sync.split()
            if len(parts) >= 5:
                pen = parts[0] == "1"
                phase = parts[1]
                progress = float(parts[2])
                err_mm = float(parts[3])
                jitter_us = float(parts[4])

                if pen != self.last_pen:
                    self.last_pen = pen
                    self.pen_pub.publish(Bool(data=pen))

                if now - self.last_telem_emit >= 0.1:
                    self.last_telem_emit = now
                    self.pen_pub.publish(Bool(data=pen))
                    telem = {
                        "hz": self.control_hz,
                        "phase": phase,
                        "pen": pen,
                        "progress": round(progress, 3),
                        "err_mm": round(err_mm, 3),
                        "jitter_us": round(jitter_us, 1),
                        "gain": self.last_gain_state,
                    }
                    self.telem_pub.publish(String(data=json.dumps(telem)))

    def destroy_node(self) -> None:
        self._send_udp("QUIT")
        if self.rust_proc and self.rust_proc.poll() is None:
            try:
                self.rust_proc.wait(timeout=1.5)
            except subprocess.TimeoutExpired:
                self.rust_proc.terminate()
        self.udp_rx.close()
        self.udp_tx.close()
        super().destroy_node()


def main() -> None:
    rclpy.init()
    node = OmxRtBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
