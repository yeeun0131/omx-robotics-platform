#!/usr/bin/env python3
"""Lightweight ROS 2 /joint_states -> JSON stdout bridge for OMX Digital Twin."""

from __future__ import annotations

import json
import math
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool

ARM_JOINTS = {"joint1", "joint2", "joint3", "joint4", "joint5", "gripper_joint_1"}


class JointBridgeNode(Node):
    def __init__(self) -> None:
        super().__init__("omx_twin_joint_bridge")
        self.last_emit = 0.0
        self.min_interval = 1.0 / 30.0  # 30 Hz max
        self.create_subscription(JointState, "/joint_states", self.on_js, qos_profile_sensor_data)
        # 드로잉 컨트롤러의 펜 신호: 미션 중에는 True/False, 미션이 아니면 None
        self.pen = None
        self.mission = False
        self.create_subscription(Bool, "/drawing_status", self.on_status, 10)
        self.create_subscription(Bool, "/pen_down", self.on_pen, 10)

    def on_status(self, msg: Bool) -> None:
        self.mission = bool(msg.data)
        self.pen = None  # 컨트롤러가 /pen_down을 보내기 전(또는 옛 컨트롤러)에는 예전 방식으로 그린다

    def on_pen(self, msg: Bool) -> None:
        if self.mission:
            self.pen = bool(msg.data)

    def on_js(self, msg: JointState) -> None:
        now = time.monotonic()
        if now - self.last_emit < self.min_interval:
            return
        deg_f: dict[str, float] = {}
        deg_l: dict[str, float] = {}
        for name, pos in zip(msg.name, msg.position):
            val = round(math.degrees(float(pos)), 2)
            if name in ARM_JOINTS:
                deg_f[name] = val
            elif name.startswith("leader_") and name[7:] in ARM_JOINTS:
                deg_l[name[7:]] = val
            elif name.startswith("follower_") and name[9:] in ARM_JOINTS:
                deg_f[name[9:]] = val

        payload: dict = {}
        if deg_f:
            payload["omx_f"] = deg_f
        if deg_l:
            payload["omx_l"] = deg_l
        if not payload:
            return
        payload["pen"] = self.pen

        self.last_emit = now
        sys.stdout.write(json.dumps(payload, separators=(",", ":")) + "\n")
        sys.stdout.flush()


def main() -> None:
    rclpy.init()
    node = JointBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
