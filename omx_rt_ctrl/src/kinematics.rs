//! Forward & Inverse Kinematics for ROBOTIS OMX-F based on `web/models/omx_f.urdf`.
//!
//! Joint order: [joint1, joint2, joint3, joint4, joint5] in radians.
//! Axes:
//! - joint1: +Z at (-0.01125, 0, 0.034)
//! - joint2: +Y at (0, 0, 0.0635) relative to link1
//! - joint3: +Y at (0.0415, 0, 0.11315) relative to link2
//! - joint4: +Y at (0.162, 0, 0) relative to link3
//! - joint5: +X at (0.0287, 0, 0) relative to link4
//! - end_effector_link: fixed at (0.09193, -0.0016, 0) relative to link5

use std::f64::consts::FRAC_PI_2;

pub const DOF: usize = 5;

/// Joint angle limits in radians (aligned with `teleop.py` safe operating limits).
pub const JOINT_MIN: [f64; DOF] = [
    -150.0_f64 * std::f64::consts::PI / 180.0,
    -105.0_f64 * std::f64::consts::PI / 180.0,
    -88.0_f64 * std::f64::consts::PI / 180.0,
    -110.0_f64 * std::f64::consts::PI / 180.0,
    -175.0_f64 * std::f64::consts::PI / 180.0,
];

pub const JOINT_MAX: [f64; DOF] = [
    150.0_f64 * std::f64::consts::PI / 180.0,
    95.0_f64 * std::f64::consts::PI / 180.0,
    108.0_f64 * std::f64::consts::PI / 180.0, // folded physical pose reaches ~98.5 deg
    91.0_f64 * std::f64::consts::PI / 180.0,  // physical XL330 joint4 firmware limit is ~92.4 deg
    175.0_f64 * std::f64::consts::PI / 180.0,
];

/// Exact URDF geometric constants (meters).
pub const J1_ORIGIN: [f64; 3] = [-0.01125, 0.0, 0.034];
pub const J2_ORIGIN: [f64; 3] = [0.0, 0.0, 0.0635];
pub const J3_ORIGIN: [f64; 3] = [0.0415, 0.0, 0.11315];
pub const J4_ORIGIN: [f64; 3] = [0.162, 0.0, 0.0];
pub const J5_ORIGIN: [f64; 3] = [0.0287, 0.0, 0.0];
/// Extra stylus pen protrusion beyond gripper tips (35 mm = 0.035 m).
pub const PEN_TIP_EXT_M: f64 = 0.035;
pub const EE_ORIGIN: [f64; 3] = [0.09193 + PEN_TIP_EXT_M, -0.0016, 0.0];

#[derive(Debug, Clone, Copy)]
pub struct Transform3 {
    pub r: [[f64; 3]; 3],
    pub p: [f64; 3],
}

impl Transform3 {
    pub fn identity() -> Self {
        Self {
            r: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
            p: [0.0, 0.0, 0.0],
        }
    }

    pub fn from_translation(p: [f64; 3]) -> Self {
        Self {
            r: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
            p,
        }
    }

    pub fn from_rot_x(a: f64) -> Self {
        let (s, c) = a.sin_cos();
        Self {
            r: [[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]],
            p: [0.0, 0.0, 0.0],
        }
    }

    pub fn from_rot_y(a: f64) -> Self {
        let (s, c) = a.sin_cos();
        Self {
            r: [[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]],
            p: [0.0, 0.0, 0.0],
        }
    }

    pub fn from_rot_z(a: f64) -> Self {
        let (s, c) = a.sin_cos();
        Self {
            r: [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]],
            p: [0.0, 0.0, 0.0],
        }
    }

    pub fn mul(&self, rhs: &Transform3) -> Transform3 {
        let mut r = [[0.0; 3]; 3];
        for i in 0..3 {
            for j in 0..3 {
                r[i][j] = self.r[i][0] * rhs.r[0][j]
                    + self.r[i][1] * rhs.r[1][j]
                    + self.r[i][2] * rhs.r[2][j];
            }
        }
        let p = self.transform_point(rhs.p);
        Transform3 { r, p }
    }

    pub fn transform_point(&self, v: [f64; 3]) -> [f64; 3] {
        [
            self.p[0] + self.r[0][0] * v[0] + self.r[0][1] * v[1] + self.r[0][2] * v[2],
            self.p[1] + self.r[1][0] * v[0] + self.r[1][1] * v[1] + self.r[1][2] * v[2],
            self.p[2] + self.r[2][0] * v[0] + self.r[2][1] * v[1] + self.r[2][2] * v[2],
        ]
    }

    pub fn rotate_vec(&self, v: [f64; 3]) -> [f64; 3] {
        [
            self.r[0][0] * v[0] + self.r[0][1] * v[1] + self.r[0][2] * v[2],
            self.r[1][0] * v[0] + self.r[1][1] * v[1] + self.r[1][2] * v[2],
            self.r[2][0] * v[0] + self.r[2][1] * v[1] + self.r[2][2] * v[2],
        ]
    }
}

/// Returns world transforms of `[link1, link2, link3, link4, link5]` and `end_effector_link`.
pub fn forward_kinematics_all(q: &[f64; DOF]) -> ([Transform3; DOF], Transform3) {
    let t1 = Transform3::from_translation(J1_ORIGIN).mul(&Transform3::from_rot_z(q[0]));
    let t2 = t1
        .mul(&Transform3::from_translation(J2_ORIGIN))
        .mul(&Transform3::from_rot_y(q[1]));
    let t3 = t2
        .mul(&Transform3::from_translation(J3_ORIGIN))
        .mul(&Transform3::from_rot_y(q[2]));
    let t4 = t3
        .mul(&Transform3::from_translation(J4_ORIGIN))
        .mul(&Transform3::from_rot_y(q[3]));
    let t5 = t4
        .mul(&Transform3::from_translation(J5_ORIGIN))
        .mul(&Transform3::from_rot_x(q[4]));
    let tee = t5.mul(&Transform3::from_translation(EE_ORIGIN));
    ([t1, t2, t3, t4, t5], tee)
}

/// Forward kinematics returning end-effector position `[x, y, z]` in meters.
pub fn forward_kinematics(q: &[f64; DOF]) -> [f64; 3] {
    forward_kinematics_all(q).1.p
}

/// Analytic + 3-step Newton-Raphson IK for OMX-F pen drawing.
///
/// Keeps end-effector pitch fixed (`pitch_rad`, default `+pi/2` pointing straight down)
/// and `joint5` locked (`joint5_rad`, default `+pi/2`), while accurately compensating
/// the small `-1.6 mm` Y-offset of `end_effector_link`.
pub fn inverse_kinematics_pen(
    target_xyz: [f64; 3],
    pitch_rad: f64,
    joint5_rad: f64,
) -> Result<[f64; DOF], String> {
    // 1. Base yaw (account for J1_ORIGIN.x = -0.01125)
    let dx0 = target_xyz[0] - J1_ORIGIN[0];
    let dy0 = target_xyz[1] - J1_ORIGIN[1];
    let q1 = dy0.atan2(dx0);

    // 2. Planar coordinates in the joint1-rotated vertical plane (r, z) from shoulder (joint2)
    let r_ee = dx0.hypot(dy0);
    let z_ee = target_xyz[2] - (J1_ORIGIN[2] + J2_ORIGIN[2]);

    let l4 = J5_ORIGIN[0] + EE_ORIGIN[0]; // 0.12063 m
    // Wrist (joint4) position given pitch = q2 + q3 + q4:
    // ee = wrist + (l4 * cos(pitch), -l4 * sin(pitch))
    let r_w = r_ee - l4 * pitch_rad.cos();
    let z_w = z_ee + l4 * pitch_rad.sin();

    // Link2 length & intrinsic angle from +Z toward +X
    let l2 = J3_ORIGIN[0].hypot(J3_ORIGIN[2]);
    let alpha2 = J3_ORIGIN[0].atan2(J3_ORIGIN[2]); // ~0.3515 rad
    let l3 = J4_ORIGIN[0];

    let d_sq = r_w * r_w + z_w * z_w;
    let d = d_sq.sqrt();
    if d > l2 + l3 - 1e-6 || d < (l2 - l3).abs() + 1e-6 {
        return Err(format!(
            "Target {:?} unreachable (wrist dist {:.4} m, range [{:.4}, {:.4}] m)",
            target_xyz,
            d,
            (l2 - l3).abs(),
            l2 + l3
        ));
    }

    // Elbow-up configuration:
    // link2 vector in (r, z): (l2*sin(q2 + alpha2), l2*cos(q2 + alpha2))
    // link3 vector in (r, z): (l3*cos(q2 + q3), -l3*sin(q2 + q3))
    // Let phi = q2 + alpha2 (angle from +Z toward +X)
    // and psi = q2 + q3 (angle from +X toward -Z).
    // Notice dot(u2, u3) = sin(phi)*cos(psi) - cos(phi)*sin(psi) = sin(phi - psi) = sin(alpha2 - q3)
    // By law of cosines: d^2 = l2^2 + l3^2 + 2*l2*l3*sin(alpha2 - q3)
    let sin_val = ((d_sq - l2 * l2 - l3 * l3) / (2.0 * l2 * l3)).clamp(-1.0, 1.0);
    // Elbow-up picks (alpha2 - q3) in [-pi/2, +pi/2], so q3 = alpha2 - asin(sin_val)
    let q3_init = alpha2 - sin_val.asin();

    // Solve phi = q2 + alpha2 from:
    // r_w = (l2 + l3*sin(alpha2 - q3))*sin(phi) + (l3*cos(alpha2 - q3))*cos(phi)
    // z_w = (l2 + l3*sin(alpha2 - q3))*cos(phi) - (l3*cos(alpha2 - q3))*sin(phi)
    let a = l2 + l3 * (alpha2 - q3_init).sin();
    let b = l3 * (alpha2 - q3_init).cos();
    let phi = (a * r_w - b * z_w).atan2(a * z_w + b * r_w);
    let q2_init = phi - alpha2;
    let q4_init = pitch_rad - q2_init - q3_init;

    let mut q = [q1, q2_init, q3_init, q4_init, joint5_rad];

    // 3. Refine (q1, q2, q3) with 4 damped Newton steps to eliminate the -1.6 mm Y-offset
    // while keeping q2 + q3 + q4 = pitch_rad and q5 = joint5_rad exact.
    let eps = 1e-6;
    for _ in 0..5 {
        let p = forward_kinematics(&q);
        let err = [target_xyz[0] - p[0], target_xyz[1] - p[1], target_xyz[2] - p[2]];
        if err[0] * err[0] + err[1] * err[1] + err[2] * err[2] < 1e-12 {
            break;
        }
        // Numerical 3x3 Jacobian w.r.t. (q1, q2, q3) with q4 = pitch - q2 - q3
        let mut j = [[0.0; 3]; 3];
        for col in 0..3 {
            let mut qp = q;
            qp[col] += eps;
            if col == 1 || col == 2 {
                qp[3] = pitch_rad - qp[1] - qp[2];
            }
            let pp = forward_kinematics(&qp);
            j[0][col] = (pp[0] - p[0]) / eps;
            j[1][col] = (pp[1] - p[1]) / eps;
            j[2][col] = (pp[2] - p[2]) / eps;
        }
        if let Some(dq) = solve_3x3(&j, &err) {
            q[0] += dq[0];
            q[1] += dq[1];
            q[2] += dq[2];
            q[3] = pitch_rad - q[1] - q[2];
        } else {
            break;
        }
    }

    // 4. Verify joint limits
    for i in 0..DOF {
        if q[i] < JOINT_MIN[i] || q[i] > JOINT_MAX[i] {
            return Err(format!(
                "Joint {} out of safe limit: {:.2} deg not in [{:.1}, {:.1}]",
                i + 1,
                q[i].to_degrees(),
                JOINT_MIN[i].to_degrees(),
                JOINT_MAX[i].to_degrees()
            ));
        }
    }

    Ok(q)
}

/// Default ergonomic pen-down pitch (76 deg instead of 90 deg) so physical joint4
/// stays comfortably below its ~92.4 deg firmware limit across the entire drawing workspace.
pub const DEFAULT_PEN_PITCH_RAD: f64 = 76.0 * std::f64::consts::PI / 180.0;

/// Default pen-down IK helper (pitch = 76 deg, joint5 = 0 deg so wrist camera faces upright).
pub fn inverse_kinematics_default(target_xyz: [f64; 3]) -> Result<[f64; DOF], String> {
    inverse_kinematics_pen(target_xyz, DEFAULT_PEN_PITCH_RAD, 0.0)
}

fn solve_3x3(a: &[[f64; 3]; 3], b: &[f64; 3]) -> Option<[f64; 3]> {
    let det = a[0][0] * (a[1][1] * a[2][2] - a[1][2] * a[2][1])
        - a[0][1] * (a[1][0] * a[2][2] - a[1][2] * a[2][0])
        + a[0][2] * (a[1][0] * a[2][1] - a[1][1] * a[2][0]);
    if det.abs() < 1e-12 {
        return None;
    }
    let inv = 1.0 / det;
    let x0 = (b[0] * (a[1][1] * a[2][2] - a[1][2] * a[2][1])
        - a[0][1] * (b[1] * a[2][2] - a[1][2] * b[2])
        + a[0][2] * (b[1] * a[2][1] - a[1][1] * b[2]))
        * inv;
    let x1 = (a[0][0] * (b[1] * a[2][2] - a[1][2] * b[2])
        - b[0] * (a[1][0] * a[2][2] - a[1][2] * a[2][0])
        + a[0][2] * (a[1][0] * b[2] - b[1] * a[2][0]))
        * inv;
    let x2 = (a[0][0] * (a[1][1] * b[2] - b[1] * a[2][1])
        - a[0][1] * (a[1][0] * b[2] - b[1] * a[2][0])
        + b[0] * (a[1][0] * a[2][1] - a[1][1] * a[2][0]))
        * inv;
    Some([x0, x1, x2])
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_fk_ik_roundtrip_workspace() {
        let targets = [
            [0.18, 0.0, 0.025],
            [0.14, 0.06, 0.025],
            [0.22, -0.08, 0.040],
            [0.124, 0.0, 0.081], // home position
            [0.24, 0.09, 0.015],
        ];
        for tgt in targets {
            let q = inverse_kinematics_default(tgt).expect("IK should succeed");
            let p = forward_kinematics(&q);
            let err = ((p[0] - tgt[0]).powi(2) + (p[1] - tgt[1]).powi(2) + (p[2] - tgt[2]).powi(2)).sqrt();
            assert!(
                err < 1e-5,
                "IK roundtrip error too high for {:?}: got {:?} (err={:.3e} m)",
                tgt,
                p,
                err
            );
        }
    }
}
