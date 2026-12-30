"""Exact 5-DOF SE(3) Kinematics, Coordinate Frame Transforms, and Safety Check for ROBOTIS OMX-F.

Pure Python 3.12 standard library only (zero numpy/scipy dependency).
Matches `/home/lye/OMX/web/models/omx_f.urdf` and `/home/lye/OMX/omx_rt_ctrl/src/kinematics.rs`:
  - Internal units: meters, radians
  - External API units: millimeters (mm), degrees (deg)
  - Joint order: [joint1, joint2, joint3, joint4, joint5]
  - Task pose (posx): [x_mm, y_mm, z_mm, pitch_deg, roll_deg]
    where pitch = q2 + q3 + q4 (0 deg horizontal +X, +90 deg straight down -Z), roll = q5.
"""

from __future__ import annotations

import math
from typing import Dict, List, Optional, Sequence, Tuple

Mat4 = List[List[float]]

# Operating joint limits in degrees (aligned with teleop.py & omx_rt_ctrl)
JOINT_NAMES: Tuple[str, ...] = ("joint1", "joint2", "joint3", "joint4", "joint5")
JOINT_LIMITS_DEG: Tuple[Tuple[float, float], ...] = (
    (-150.0, 150.0),
    (-105.0, 93.0),
    (-88.0, 94.0),
    (-110.0, 110.0),
    (-175.0, 175.0),
)
GRIPPER_LIMIT_DEG: Tuple[float, float] = (0.0, 63.0)

# Exact URDF geometric constants (meters)
J1_ORIGIN = (-0.01125, 0.0, 0.034)
J2_ORIGIN = (0.0, 0.0, 0.0635)
J3_ORIGIN = (0.0415, 0.0, 0.11315)
J4_ORIGIN = (0.162, 0.0, 0.0)
J5_ORIGIN = (0.0287, 0.0, 0.0)

DEFAULT_TCP_GRIPPER_MM = [91.93, -1.60, 0.0]
DEFAULT_TCP_PEN_MM = [112.0, 0.0, -18.5]


def clamp(v: float, lo: float, hi: float) -> float:
    return lo if v < lo else (hi if v > hi else v)


def mat4_identity() -> Mat4:
    return [
        [1.0, 0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ]


def mat4_translation(x: float, y: float, z: float) -> Mat4:
    return [
        [1.0, 0.0, 0.0, x],
        [0.0, 1.0, 0.0, y],
        [0.0, 0.0, 1.0, z],
        [0.0, 0.0, 0.0, 1.0],
    ]


def mat4_rot_x(a: float) -> Mat4:
    c, s = math.cos(a), math.sin(a)
    return [
        [1.0, 0.0, 0.0, 0.0],
        [0.0, c, -s, 0.0],
        [0.0, s, c, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ]


def mat4_rot_y(a: float) -> Mat4:
    c, s = math.cos(a), math.sin(a)
    return [
        [c, 0.0, s, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [-s, 0.0, c, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ]


def mat4_rot_z(a: float) -> Mat4:
    c, s = math.cos(a), math.sin(a)
    return [
        [c, -s, 0.0, 0.0],
        [s, c, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ]


def mat4_mul(a: Mat4, b: Mat4) -> Mat4:
    out = [[0.0] * 4 for _ in range(4)]
    for i in range(4):
        ai0, ai1, ai2, ai3 = a[i]
        for j in range(4):
            out[i][j] = ai0 * b[0][j] + ai1 * b[1][j] + ai2 * b[2][j] + ai3 * b[3][j]
    return out


def mat4_inv_rigid(t: Mat4) -> Mat4:
    """Inverse of a rigid SE(3) homogeneous transform."""
    r00, r01, r02, px = t[0]
    r10, r11, r12, py = t[1]
    r20, r21, r22, pz = t[2]
    tx = -(r00 * px + r10 * py + r20 * pz)
    ty = -(r01 * px + r11 * py + r21 * pz)
    tz = -(r02 * px + r12 * py + r22 * pz)
    return [
        [r00, r10, r20, tx],
        [r01, r11, r21, ty],
        [r02, r12, r22, tz],
        [0.0, 0.0, 0.0, 1.0],
    ]


def mat4_rot_vec(t: Mat4, v: Sequence[float]) -> List[float]:
    return [
        t[0][0] * v[0] + t[0][1] * v[1] + t[0][2] * v[2],
        t[1][0] * v[0] + t[1][1] * v[1] + t[1][2] * v[2],
        t[2][0] * v[0] + t[2][1] * v[1] + t[2][2] * v[2],
    ]


def mat4_transform_pt(t: Mat4, p: Sequence[float]) -> List[float]:
    return [
        t[0][0] * p[0] + t[0][1] * p[1] + t[0][2] * p[2] + t[0][3],
        t[1][0] * p[0] + t[1][1] * p[1] + t[1][2] * p[2] + t[1][3],
        t[2][0] * p[0] + t[2][1] * p[1] + t[2][2] * p[2] + t[2][3],
    ]


def user_frame_matrix(origin_mm: Sequence[float], rpy_deg: Sequence[float]) -> Mat4:
    """Build T_base_user (origin in meters, fixed-axis XYZ = Rz(yaw)*Ry(pitch)*Rx(roll))."""
    ox, oy, oz = origin_mm[0] * 0.001, origin_mm[1] * 0.001, origin_mm[2] * 0.001
    rx, ry, rz = math.radians(rpy_deg[0]), math.radians(rpy_deg[1]), math.radians(rpy_deg[2])
    t = mat4_translation(ox, oy, oz)
    t = mat4_mul(t, mat4_rot_z(rz))
    t = mat4_mul(t, mat4_rot_y(ry))
    t = mat4_mul(t, mat4_rot_x(rx))
    return t


def clamp_joints_deg(q_deg: Sequence[float]) -> List[float]:
    return [clamp(float(q_deg[i]), JOINT_LIMITS_DEG[i][0], JOINT_LIMITS_DEG[i][1]) for i in range(5)]


def check_joint_limits(q_deg: Sequence[float]) -> Tuple[bool, str]:
    for i in range(5):
        lo, hi = JOINT_LIMITS_DEG[i]
        if q_deg[i] < lo - 1e-6 or q_deg[i] > hi + 1e-6:
            return False, f"J{i + 1} 한계 초과 ({q_deg[i]:.2f}°, 허용 {lo:.0f}~{hi:.0f}°)"
    return True, ""


def forward_kinematics_all(
    q_deg: Sequence[float],
    tcp_xyz_mm: Sequence[float] = DEFAULT_TCP_GRIPPER_MM,
) -> Tuple[List[Mat4], Mat4]:
    """Return transforms for [link1, link2, link3, link4, link5] and TCP in meters."""
    q = [math.radians(float(v)) for v in q_deg]
    t1 = mat4_mul(mat4_translation(*J1_ORIGIN), mat4_rot_z(q[0]))
    t2 = mat4_mul(mat4_mul(t1, mat4_translation(*J2_ORIGIN)), mat4_rot_y(q[1]))
    t3 = mat4_mul(mat4_mul(t2, mat4_translation(*J3_ORIGIN)), mat4_rot_y(q[2]))
    t4 = mat4_mul(mat4_mul(t3, mat4_translation(*J4_ORIGIN)), mat4_rot_y(q[3]))
    t5 = mat4_mul(mat4_mul(t4, mat4_translation(*J5_ORIGIN)), mat4_rot_x(q[4]))
    tx, ty, tz = tcp_xyz_mm[0] * 0.001, tcp_xyz_mm[1] * 0.001, tcp_xyz_mm[2] * 0.001
    t_tcp = mat4_mul(t5, mat4_translation(tx, ty, tz))
    return [t1, t2, t3, t4, t5], t_tcp


def forward_kinematics(
    q_deg: Sequence[float],
    tcp_xyz_mm: Sequence[float] = DEFAULT_TCP_GRIPPER_MM,
) -> Tuple[Mat4, List[float]]:
    """Return (T_base_tcp in meters, [x_mm, y_mm, z_mm, pitch_deg, roll_deg])."""
    _, t_tcp = forward_kinematics_all(q_deg, tcp_xyz_mm)
    pitch_deg = float(q_deg[1]) + float(q_deg[2]) + float(q_deg[3])
    roll_deg = float(q_deg[4])
    posx = [
        t_tcp[0][3] * 1000.0,
        t_tcp[1][3] * 1000.0,
        t_tcp[2][3] * 1000.0,
        pitch_deg,
        roll_deg,
    ]
    return t_tcp, posx


def pose_in_frame(
    q_deg: Sequence[float],
    tcp_xyz_mm: Sequence[float] = DEFAULT_TCP_GRIPPER_MM,
    frame_name: str = "Base",
    user_frame: Optional[Dict] = None,
) -> List[float]:
    """Return current TCP pose [x_mm, y_mm, z_mm, pitch_deg, roll_deg] in requested frame."""
    _, base_pose = forward_kinematics(q_deg, tcp_xyz_mm)
    fname = (frame_name or "Base").replace("DR_", "").capitalize()
    if fname == "Base":
        return base_pose
    if fname == "Tool":
        # Current TCP frame relative to itself is origin; deltas still act along TCP axes.
        return [0.0, 0.0, 0.0, 0.0, 0.0]
    if fname == "User":
        origin = (user_frame or {}).get("origin_mm", [0.0, 0.0, 0.0])
        rpy = (user_frame or {}).get("rpy_deg", [0.0, 0.0, 0.0])
        t_user_base = mat4_inv_rigid(user_frame_matrix(origin, rpy))
        p_m = [base_pose[0] * 0.001, base_pose[1] * 0.001, base_pose[2] * 0.001]
        pu = mat4_transform_pt(t_user_base, p_m)
        return [
            pu[0] * 1000.0,
            pu[1] * 1000.0,
            pu[2] * 1000.0,
            base_pose[3] - float(rpy[1]),
            base_pose[4] - float(rpy[0]),
        ]
    return base_pose


def apply_task_delta(
    q_deg: Sequence[float],
    delta_5d: Sequence[float],
    ref_frame: str = "Base",
    tcp_xyz_mm: Sequence[float] = DEFAULT_TCP_GRIPPER_MM,
    user_frame: Optional[Dict] = None,
) -> List[float]:
    """Apply [dx_mm, dy_mm, dz_mm, dpitch_deg, droll_deg] in Base/User/Tool frame -> Base posx."""
    t_tcp, base_pose = forward_kinematics(q_deg, tcp_xyz_mm)
    dvec = [float(delta_5d[0]), float(delta_5d[1]), float(delta_5d[2])]
    fname = (ref_frame or "Base").replace("DR_", "").capitalize()

    if fname == "Tool":
        delta_base = mat4_rot_vec(t_tcp, dvec)
    elif fname == "User":
        origin = (user_frame or {}).get("origin_mm", [0.0, 0.0, 0.0])
        rpy = (user_frame or {}).get("rpy_deg", [0.0, 0.0, 0.0])
        t_base_user = user_frame_matrix(origin, rpy)
        delta_base = mat4_rot_vec(t_base_user, dvec)
    else:
        delta_base = dvec

    return [
        base_pose[0] + delta_base[0],
        base_pose[1] + delta_base[1],
        base_pose[2] + delta_base[2],
        base_pose[3] + float(delta_5d[3]),
        base_pose[4] + float(delta_5d[4]),
    ]


def _wrap_deg(a: float) -> float:
    return ((a + 180.0) % 360.0) - 180.0


def _solve_linear_5x5(a: List[List[float]], b: List[float]) -> Optional[List[float]]:
    """Gaussian elimination with partial pivoting for 5x5 system."""
    n = 5
    m = [list(a[i]) + [b[i]] for i in range(n)]
    for col in range(n):
        piv = max(range(col, n), key=lambda r: abs(m[r][col]))
        if abs(m[piv][col]) < 1e-12:
            return None
        if piv != col:
            m[col], m[piv] = m[piv], m[col]
        diag = m[col][col]
        for r in range(col + 1, n):
            factor = m[r][col] / diag
            for c in range(col, n + 1):
                m[r][c] -= factor * m[col][c]
    x = [0.0] * n
    for r in range(n - 1, -1, -1):
        s = m[r][n]
        for c in range(r + 1, n):
            s -= m[r][c] * x[c]
        x[r] = s / m[r][r]
    return x


def _analytic_seed(
    target_posx_base: Sequence[float],
    tcp_xyz_mm: Sequence[float],
    elbow_sign: float = 1.0,
) -> Optional[List[float]]:
    """Analytical 5-DOF IK seed in degrees with exact wrist offset compensation."""
    tx_m = float(target_posx_base[0]) * 0.001
    ty_m = float(target_posx_base[1]) * 0.001
    tz_m = float(target_posx_base[2]) * 0.001
    pitch = math.radians(float(target_posx_base[3]))
    roll = math.radians(float(target_posx_base[4]))

    # TCP vector in link4 frame after RotX(roll) on link5
    ox, oy, oz = tcp_xyz_mm[0] * 0.001, tcp_xyz_mm[1] * 0.001, tcp_xyz_mm[2] * 0.001
    cr, sr = math.cos(roll), math.sin(roll)
    vx = J5_ORIGIN[0] + ox
    vy = cr * oy - sr * oz
    vz = sr * oy + cr * oz

    # Base yaw accounting for J1_ORIGIN and lateral offset vy
    dx0 = tx_m - J1_ORIGIN[0]
    dy0 = ty_m - J1_ORIGIN[1]
    r_tot = math.hypot(dx0, dy0)
    if r_tot < abs(vy) + 1e-6:
        return None
    yaw_offset = math.asin(clamp(vy / r_tot, -1.0, 1.0))
    q1 = math.atan2(dy0, dx0) - yaw_offset

    # Planar projection in joint1 vertical plane
    r_ee = math.sqrt(max(0.0, r_tot * r_tot - vy * vy))
    z_ee = tz_m - (J1_ORIGIN[2] + J2_ORIGIN[2])

    # Wrist (joint4) position from RotY(pitch) * [vx, 0, vz]
    cp, sp = math.cos(pitch), math.sin(pitch)
    r_w = r_ee - (cp * vx + sp * vz)
    z_w = z_ee - (-sp * vx + cp * vz)

    # Link2 (J2->J3) and Link3 (J3->J4)
    l2 = math.hypot(J3_ORIGIN[0], J3_ORIGIN[2])
    alpha2 = math.atan2(J3_ORIGIN[0], J3_ORIGIN[2])  # angle from +Z toward +X
    l3 = J4_ORIGIN[0]

    d = math.hypot(r_w, z_w)
    if d > l2 + l3 - 1e-6 or d < abs(l2 - l3) + 1e-6:
        return None

    # Law of cosines for internal bend angle relative to link2 vector
    cos_b = clamp((d * d - l2 * l2 - l3 * l3) / (2.0 * l2 * l3), -1.0, 1.0)
    phi = elbow_sign * math.acos(cos_b)
    beta = math.atan2(r_w, z_w)
    gamma = math.atan2(l3 * math.sin(phi), l2 + l3 * math.cos(phi))

    # At q2=0 link2 points along alpha2 from +Z; at q3=0 link3 points along +X (pi/2 from +Z)
    q2 = beta - gamma - alpha2
    q3 = phi + alpha2 - math.pi / 2.0
    q4 = pitch - q2 - q3

    return [
        _wrap_deg(math.degrees(q1)),
        _wrap_deg(math.degrees(q2)),
        _wrap_deg(math.degrees(q3)),
        _wrap_deg(math.degrees(q4)),
        _wrap_deg(math.degrees(roll)),
    ]


def _refine_ik_newton(
    q_init_deg: Sequence[float],
    target_posx_base: Sequence[float],
    tcp_xyz_mm: Sequence[float],
    max_iters: int = 12,
) -> List[float]:
    """Damped 5x5 finite-difference Newton-Raphson refinement in (m, rad)."""
    q = list(q_init_deg)
    t_m = [
        float(target_posx_base[0]) * 0.001,
        float(target_posx_base[1]) * 0.001,
        float(target_posx_base[2]) * 0.001,
        math.radians(float(target_posx_base[3])),
        math.radians(float(target_posx_base[4])),
    ]
    eps_deg = 1e-3
    damping = 1e-6

    def err_vec(qd: Sequence[float]) -> List[float]:
        _, p = forward_kinematics(qd, tcp_xyz_mm)
        return [
            t_m[0] - p[0] * 0.001,
            t_m[1] - p[1] * 0.001,
            t_m[2] - p[2] * 0.001,
            math.radians(_wrap_deg(math.degrees(t_m[3]) - p[3])),
            math.radians(_wrap_deg(math.degrees(t_m[4]) - p[4])),
        ]

    for _ in range(max_iters):
        e = err_vec(q)
        pos_err = math.sqrt(e[0] ** 2 + e[1] ** 2 + e[2] ** 2)
        ori_err = max(abs(e[3]), abs(e[4]))
        if pos_err < 1.5e-5 and ori_err < 2e-4:
            break

        # Build 5x5 Jacobian (columns in deg^-1)
        jmat = [[0.0] * 5 for _ in range(5)]
        for col in range(5):
            qp = list(q)
            qp[col] += eps_deg
            ep = err_vec(qp)
            # d(f)/d(q_col) = -(ep - e) / eps
            for row in range(5):
                jmat[row][col] = -(ep[row] - e[row]) / eps_deg

        # Normal equations (J^T J + lambda I) dq = J^T e
        jtj = [[0.0] * 5 for _ in range(5)]
        jte = [0.0] * 5
        for i in range(5):
            for k in range(5):
                s = 0.0
                for r in range(5):
                    s += jmat[r][i] * jmat[r][k]
                jtj[i][k] = s + (damping if i == k else 0.0)
            jte[i] = sum(jmat[r][i] * e[r] for r in range(5))

        dq = _solve_linear_5x5(jtj, jte)
        if dq is None:
            break

        # Clamp step to prevent wild jumps near singularities
        max_step = max(abs(v) for v in dq)
        scale = min(1.0, 10.0 / max_step) if max_step > 1e-9 else 1.0
        for i in range(5):
            q[i] += dq[i] * scale

    return q


def inverse_kinematics(
    target_posx_base: Sequence[float],
    tcp_xyz_mm: Sequence[float] = DEFAULT_TCP_GRIPPER_MM,
    seed_q_deg: Optional[Sequence[float]] = None,
) -> Tuple[Optional[List[float]], str]:
    """Solve 5-DOF IK for target [x_mm, y_mm, z_mm, pitch_deg, roll_deg] in Base frame.

    Returns (q_deg_5, "") on success or (None, reason_str) on failure.
    """
    candidates: List[List[float]] = []
    for elbow in (1.0, -1.0):
        s = _analytic_seed(target_posx_base, tcp_xyz_mm, elbow_sign=elbow)
        if s is not None:
            candidates.append(s)
    if seed_q_deg is not None and len(seed_q_deg) >= 5:
        candidates.append(list(seed_q_deg[:5]))

    if not candidates:
        return None, "도달 불가 영역 (작업 반경 밖)"

    best_q: Optional[List[float]] = None
    best_score = float("inf")
    last_reason = "도달 불가 영역 또는 관절 한계 초과"

    for cand in candidates:
        refined = _refine_ik_newton(cand, target_posx_base, tcp_xyz_mm)
        ok_lim, lim_msg = check_joint_limits(refined)
        if not ok_lim:
            last_reason = lim_msg
            continue
        _, achieved = forward_kinematics(refined, tcp_xyz_mm)
        pos_err_mm = math.sqrt(
            (achieved[0] - target_posx_base[0]) ** 2
            + (achieved[1] - target_posx_base[1]) ** 2
            + (achieved[2] - target_posx_base[2]) ** 2
        )
        ori_err_deg = max(
            abs(_wrap_deg(achieved[3] - target_posx_base[3])),
            abs(_wrap_deg(achieved[4] - target_posx_base[4])),
        )
        if pos_err_mm > 0.2 or ori_err_deg > 0.2:
            last_reason = f"IK 수렴 오차 초과 (위치 {pos_err_mm:.2f}mm, 자세 {ori_err_deg:.2f}°)"
            continue

        if seed_q_deg is not None and len(seed_q_deg) >= 5:
            dist = sum((refined[i] - seed_q_deg[i]) ** 2 for i in range(5))
        else:
            # Prefer standard elbow-up (positive q3/bent elbow configuration)
            dist = 0.0 if refined[2] >= -5.0 else 1000.0
        if dist < best_score:
            best_score = dist
            best_q = refined

    if best_q is None:
        return None, last_reason
    return best_q, ""


def lowest_point_mm(q_deg: Sequence[float], grip_deg: float = 0.0) -> float:
    """Lowest point of wrist/gripper above base bottom in mm (ported from teleop.py)."""
    _, q2, q3, q4, q5, grip = (math.radians(float(v)) for v in list(q_deg[:5]) + [grip_deg])

    def move(x: float, z: float, pitch: float, dx: float, dz: float) -> Tuple[float, float]:
        return (
            x + math.cos(pitch) * dx + math.sin(pitch) * dz,
            z - math.sin(pitch) * dx + math.cos(pitch) * dz,
        )

    x, z = -0.01125, 0.034 + 0.0635
    x, z = move(x, z, q2, 0.0415, 0.11315)
    elbow = z
    x, z = move(x, z, q2 + q3, 0.162, 0.0)
    wrist = z - 0.0225
    pitch = q2 + q3 + q4
    points = [elbow - 0.027, wrist]
    for y in (0.0075 + 0.065 * math.sin(grip), -0.0108 - 0.065 * math.sin(grip)):
        tip = (0.0287 + 0.0295 + 0.065 * math.cos(grip), y)
        for edge in (0.021, -0.021):
            local_z = math.sin(q5) * tip[1] + math.cos(q5) * edge
            points.append(move(x, z, pitch, tip[0], local_z)[1])
    return min(points) * 1000.0
