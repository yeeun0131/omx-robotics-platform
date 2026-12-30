"""Industrial Motion Planner for ROBOTIS OMX-F: `movej` & dense Cartesian `movel`.

Pure Python 3.12 standard library only.
Provides:
  - PlannedTrajectory (sampled joint knots + Quintic S-Curve time-scaling + 3D TCP preview)
  - plan_movej(...) with joint-limit and floor-safety validation
  - plan_movel(...) with 2mm Cartesian interpolation, singularity guard, and floor-safety validation
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import List, Optional, Sequence, Tuple

from .kinematics import (
    DEFAULT_TCP_GRIPPER_MM,
    GRIPPER_LIMIT_DEG,
    check_joint_limits,
    clamp,
    clamp_joints_deg,
    forward_kinematics,
    inverse_kinematics,
    lowest_point_mm,
)


def _wrap_deg(a: float) -> float:
    return ((a + 180.0) % 360.0) - 180.0


def _quintic_s(u: float) -> float:
    u = clamp(u, 0.0, 1.0)
    return u * u * u * (10.0 - 15.0 * u + 6.0 * u * u)


def _downsample_path(pts: List[List[float]], max_pts: int = 60) -> List[List[float]]:
    if len(pts) <= max_pts:
        return [[round(v, 2) for v in p] for p in pts]
    out: List[List[float]] = []
    n = len(pts)
    for k in range(max_pts):
        idx = round(k * (n - 1) / (max_pts - 1))
        out.append([round(v, 2) for v in pts[idx]])
    return out


@dataclass
class PlannedTrajectory:
    kind: str  # "movej" | "movel"
    q_knots: List[List[float]]
    start_grip: float
    goal_grip: float
    duration_s: float
    label: str = "Motion"
    blend_r_mm: float = 0.0
    path_mm: List[List[float]] = field(default_factory=list)
    u: float = 0.0

    def eval_at(self, u: float) -> Tuple[List[float], float]:
        s = _quintic_s(u)
        n = len(self.q_knots)
        if n == 1:
            q = list(self.q_knots[0])
        else:
            pos = s * (n - 1)
            i = min(int(pos), n - 2)
            frac = pos - i
            q0 = self.q_knots[i]
            q1 = self.q_knots[i + 1]
            q = [q0[j] + (q1[j] - q0[j]) * frac for j in range(5)]
        grip = self.start_grip + (self.goal_grip - self.start_grip) * s
        return q, grip


def plan_movej(
    q_start: Sequence[float],
    grip_start: float,
    target_q: Sequence[float],
    grip_goal: Optional[float] = None,
    vel_deg_s: float = 60.0,
    acc_deg_s2: float = 120.0,
    tcp_xyz_mm: Sequence[float] = DEFAULT_TCP_GRIPPER_MM,
    floor_z_mm: float = 5.0,
    max_vel_limit: float = 60.0,
    time_s: float = 0.0,
    blend_r_mm: float = 0.0,
    label: str = "MoveJ",
) -> Tuple[Optional[PlannedTrajectory], str]:
    """Plan a joint-space Quintic S-Curve trajectory with floor & limit validation."""
    qs = clamp_joints_deg(q_start)
    goal = list(float(v) for v in target_q[:5])
    ok_lim, lim_msg = check_joint_limits(goal)
    if not ok_lim:
        return None, f"MoveJ 관절 한계 초과: {lim_msg}"

    gs = clamp(float(grip_start), *GRIPPER_LIMIT_DEG)
    gg = clamp(float(grip_goal if grip_goal is not None else gs), *GRIPPER_LIMIT_DEG)

    start_low = lowest_point_mm(qs, gs)
    n_samples = 24
    q_knots: List[List[float]] = []
    path_raw: List[List[float]] = []
    for k in range(n_samples + 1):
        alpha = k / n_samples
        qk = [qs[j] + (goal[j] - qs[j]) * alpha for j in range(5)]
        gk = gs + (gg - gs) * alpha
        if k > 0:
            low_k = lowest_point_mm(qk, gk)
            if low_k < floor_z_mm and low_k < start_low - 0.1:
                return None, f"MoveJ 경로가 바닥 안전 한계({floor_z_mm:.1f}mm)를 침범합니다 (예상 {low_k:.1f}mm)."
        q_knots.append(qk)
        _, fk = forward_kinematics(qk, tcp_xyz_mm)
        path_raw.append(fk[:3])

    max_dq = max(abs(goal[j] - qs[j]) for j in range(5))
    dgrip = abs(gg - gs)
    if max_dq < 0.03 and dgrip < 0.1:
        dur = 0.05
    elif time_s and time_s > 0.0:
        dur = max(0.05, float(time_s))
    else:
        v_eff = clamp(float(vel_deg_s), 1.0, max(5.0, float(max_vel_limit)))
        a_eff = max(5.0, float(acc_deg_s2))
        # Quintic peak velocity factor = 1.875, peak accel factor = 5.7735
        dur = max(0.25, 1.875 * max_dq / v_eff, math.sqrt(5.7735 * max_dq / a_eff))
        if dgrip > 0.1:
            dur = max(dur, 1.875 * dgrip / 90.0)

    return (
        PlannedTrajectory(
            kind="movej",
            q_knots=q_knots,
            start_grip=gs,
            goal_grip=gg,
            duration_s=dur,
            label=label,
            blend_r_mm=max(0.0, float(blend_r_mm)),
            path_mm=_downsample_path(path_raw, 48),
        ),
        "",
    )


def plan_movel(
    q_start: Sequence[float],
    grip_start: float,
    target_posx_base: Sequence[float],
    grip_goal: Optional[float] = None,
    vel_mm_s: float = 50.0,
    acc_mm_s2: float = 100.0,
    tcp_xyz_mm: Sequence[float] = DEFAULT_TCP_GRIPPER_MM,
    floor_z_mm: float = 5.0,
    max_vel_limit: float = 60.0,
    time_s: float = 0.0,
    blend_r_mm: float = 0.0,
    label: str = "MoveL",
) -> Tuple[Optional[PlannedTrajectory], str]:
    """Plan a dense Cartesian straight-line trajectory via continuous seeded 5-DOF IK."""
    qs = clamp_joints_deg(q_start)
    gs = clamp(float(grip_start), *GRIPPER_LIMIT_DEG)
    gg = clamp(float(grip_goal if grip_goal is not None else gs), *GRIPPER_LIMIT_DEG)

    _, start_posx = forward_kinematics(qs, tcp_xyz_mm)
    target = [float(v) for v in target_posx_base[:5]]

    dist_mm = math.sqrt(
        (target[0] - start_posx[0]) ** 2
        + (target[1] - start_posx[1]) ** 2
        + (target[2] - start_posx[2]) ** 2
    )
    dpitch = _wrap_deg(target[3] - start_posx[3])
    droll = _wrap_deg(target[4] - start_posx[4])
    ang_deg = max(abs(dpitch), abs(droll))

    if dist_mm < 0.05 and ang_deg < 0.05 and abs(gg - gs) < 0.1:
        return (
            PlannedTrajectory(
                kind="movel",
                q_knots=[qs, qs],
                start_grip=gs,
                goal_grip=gg,
                duration_s=0.05,
                label=label,
                blend_r_mm=max(0.0, float(blend_r_mm)),
                path_mm=[[round(v, 2) for v in start_posx[:3]]],
            ),
            "",
        )

    n_steps = int(clamp(max(12, math.ceil(dist_mm / 2.0), math.ceil(ang_deg / 2.0)), 12, 250))
    start_low = lowest_point_mm(qs, gs)
    max_allowed_jump = max(18.0, 2.5 * ang_deg / n_steps + 12.0)

    q_knots: List[List[float]] = [list(qs)]
    path_raw: List[List[float]] = [list(start_posx[:3])]
    prev_q = list(qs)

    for k in range(1, n_steps + 1):
        alpha = k / n_steps
        pt = [
            start_posx[0] + alpha * (target[0] - start_posx[0]),
            start_posx[1] + alpha * (target[1] - start_posx[1]),
            start_posx[2] + alpha * (target[2] - start_posx[2]),
            start_posx[3] + alpha * dpitch,
            start_posx[4] + alpha * droll,
        ]
        qk, err = inverse_kinematics(pt, tcp_xyz_mm=tcp_xyz_mm, seed_q_deg=prev_q)
        if qk is None:
            return None, f"MoveL 직선 경로 IK 실패 ({int(alpha * 100)}% 구간): {err}"

        step_jump = max(abs(qk[j] - prev_q[j]) for j in range(5))
        if step_jump > max_allowed_jump:
            return (
                None,
                "MoveL 직선 경로 중 특이점(Singularity) 급회전이 감지되었습니다. 경유점을 추가하거나 MoveJ를 사용하세요.",
            )

        gk = gs + (gg - gs) * alpha
        low_k = lowest_point_mm(qk, gk)
        if low_k < floor_z_mm and low_k < start_low - 0.1:
            return None, f"MoveL 경로가 바닥 안전 한계({floor_z_mm:.1f}mm)를 침범합니다 (예상 {low_k:.1f}mm)."

        q_knots.append(qk)
        path_raw.append(pt[:3])
        prev_q = qk

    # Compute joint-space travel guard so linear moves never exceed joint velocity limit
    joint_travel = [
        sum(abs(q_knots[k][j] - q_knots[k - 1][j]) for k in range(1, len(q_knots)))
        for j in range(5)
    ]
    max_j_travel = max(joint_travel)

    if time_s and time_s > 0.0:
        dur = max(0.05, float(time_s))
    else:
        v_lin = max(1.0, float(vel_mm_s))
        a_lin = max(5.0, float(acc_mm_s2))
        t_cart = max(
            0.25,
            1.875 * dist_mm / v_lin,
            math.sqrt(5.7735 * dist_mm / a_lin),
            1.875 * ang_deg / 45.0,
        )
        t_joint_guard = 1.875 * max_j_travel / max(5.0, float(max_vel_limit))
        dur = max(t_cart, t_joint_guard)

    return (
        PlannedTrajectory(
            kind="movel",
            q_knots=q_knots,
            start_grip=gs,
            goal_grip=gg,
            duration_s=dur,
            label=label,
            blend_r_mm=max(0.0, float(blend_r_mm)),
            path_mm=_downsample_path(path_raw, 60),
        ),
        "",
    )
