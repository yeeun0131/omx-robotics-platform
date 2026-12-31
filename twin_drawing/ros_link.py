"""ROS 2 연결: 공식 OMX-F 드라이버의 각도를 받고 목표 각도를 보낸다."""
import threading
import time
from math import degrees, radians

import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from teleop import STALE, Teleop

JOINTS = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'gripper_joint_1']
PERIOD = 0.02


class RosLink:
    def __init__(self, hub, viewers):
        self.hub, self.viewers = hub, viewers
        self.teleop = Teleop()
        self.lock = threading.Lock()
        self.actual, self.turns = None, [0] * 6
        self.actual_at = self.leader_at = self.shown_at = 0.0
        self.times = []
        rclpy.init()
        self.node = rclpy.create_node('omx_twin')
        # 공식 omx_f_follower_ai.launch.py는 이 토픽으로 목표를 받는다.
        self.pub = self.node.create_publisher(JointTrajectory, '/leader/joint_trajectory', 1)
        self.node.create_subscription(JointState, '/joint_states', self._on_joint_states, 10)
        threading.Thread(target=self._spin, daemon=True).start()
        threading.Thread(target=self._loop, daemon=True).start()

    def _spin(self):
        executor = SingleThreadedExecutor()
        executor.add_node(self.node)
        try:
            executor.spin()
        except ExternalShutdownException:
            pass  # Ctrl+C로 끝낼 때

    def _on_joint_states(self, msg):
        got = dict(zip(msg.name, msg.position))
        if not all(j in got for j in JOINTS):
            return
        now = time.monotonic()
        raw = [degrees(got[j]) for j in JOINTS]
        with self.lock:
            # joint1과 그리퍼 모터는 여러 바퀴를 셀 수 있어 -180~180도로 바꾸고 바퀴 수를 따로 기억한다.
            self.turns = [round(v / 360) for v in raw]
            self.actual = [v - 360 * t for v, t in zip(raw, self.turns)]
            self.actual_at = now
            deg = dict(zip(JOINTS, (round(v, 2) for v in self.actual)))
            self.times = [t for t in self.times if now - t < 1] + [now]
            hz = len(self.times)
        if now - self.shown_at >= PERIOD * 0.9:
            self.shown_at = now
            self.hub.put('omx_f', deg, hz)

    def _send(self, command):
        msg = JointTrajectory()
        msg.joint_names = JOINTS
        point = JointTrajectoryPoint()
        point.positions = [radians(c + 360 * t) for c, t in zip(command, self.turns)]
        # Give the controller a smooth 1.5x period window (~30 ms) instead of 0-time step jump
        dur = PERIOD * 1.5
        point.time_from_start.sec = int(dur)
        point.time_from_start.nanosec = int((dur - int(dur)) * 1_000_000_000)
        msg.points = [point]
        self.pub.publish(msg)

    def _ages(self):
        now = time.monotonic()
        return now - self.actual_at, now - self.leader_at

    def _loop(self):
        last = tick = time.monotonic()
        seen, before = None, None
        while True:
            leader = self.hub.arm('omx_l')
            with self.lock:
                now = time.monotonic()
                dt, last = min(now - last, 0.05), now
                if leader and leader['t'] != seen and len(leader['deg']) == 6:
                    seen, self.leader_at = leader['t'], now
                    self.teleop.update_leader([leader['deg'][j] for j in JOINTS])
                if self.teleop.active and not self.viewers():
                    command = self.teleop.stop(self.actual, '화면이 닫혀 정지했습니다.')
                else:
                    command = self.teleop.step(now, dt, self.actual, *self._ages())
                if command:
                    self._send(command)
                lost = self.actual_at and now - self.actual_at > STALE
                status = {**self.teleop.status(), 'ready': bool(self.actual_at and not lost)}
            if lost:
                self.hub.drop('omx_f')
            if status != before:
                before = status
                self.hub.set_control(status)
            tick = max(tick + PERIOD, time.monotonic())
            time.sleep(max(0, tick - time.monotonic()))

    def control(self, action, speed):
        with self.lock:
            if action == 'start' and not self.teleop.active:
                self.teleop.start(self.actual, *self._ages(), speed)
            elif action == 'stop':
                command = self.teleop.stop(self.actual) if self.teleop.active else None
                if command:
                    self._send(command)
