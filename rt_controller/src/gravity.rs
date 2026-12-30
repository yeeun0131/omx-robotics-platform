//! Analytical Gravity Compensation for ROBOTIS OMX-F.
//!
//! Link masses and Centers of Mass (CoM) are taken directly from `web/models/omx_f.urdf`.
//! Because ID 11-13 (XL430-W250) do NOT support Current Control (Mode 0 / 5),
//! gravity torque `tau_g(q)` is converted to a position-control droop compensation offset:
//!     delta_q_g[i] = clamp(scale[i] * tau_g[i] / kp_eff[i], -max_offset[i], max_offset[i])

use crate::kinematics::{forward_kinematics_all, DOF, EE_ORIGIN};

pub const GRAVITY_G: f64 = 9.80665;

/// Link inertial definition in each link's local frame (from `web/models/omx_f.urdf`).
struct LinkInertial {
    mass_kg: f64,
    com_local: [f64; 3],
}

/// Links 1..=5 (link6 & link7 gripper fingers are folded into link5's static mass at closed grip).
const LINK_INERTIALS: [LinkInertial; DOF] = [
    // link1
    LinkInertial {
        mass_kg: 0.065987041,
        com_local: [-6.2236205e-6, 6.049232e-4, 0.047418803],
    },
    // link2
    LinkInertial {
        mass_kg: 0.087221471,
        com_local: [0.018089916, 2.9778758e-4, 0.099005452],
    },
    // link3
    LinkInertial {
        mass_kg: 0.083759129,
        com_local: [0.087398602, 4.1310065e-4, -0.003582921],
    },
    // link4
    LinkInertial {
        mass_kg: 0.029975063,
        com_local: [0.023234980, 6.7735378e-5, 0.0059761312],
    },
    // link5 + link6 + link7 (two 12.09g gripper fingers mounted at x=0.0295, local com +0.01616)
    LinkInertial {
        mass_kg: 0.043810887 + 2.0 * 0.012090677,
        com_local: [0.03432, -0.00024, 0.00881],
    },
];

/// Local joint rotation axes for joints 1..=5.
const JOINT_AXES_LOCAL: [[f64; 3]; DOF] = [
    [0.0, 0.0, 1.0], // joint1 (+Z)
    [0.0, 1.0, 0.0], // joint2 (+Y)
    [0.0, 1.0, 0.0], // joint3 (+Y)
    [0.0, 1.0, 0.0], // joint4 (+Y)
    [1.0, 0.0, 0.0], // joint5 (+X)
];

#[derive(Debug, Clone)]
pub struct GravityCompConfig {
    /// Additional pen payload mass (kg) held at `end_effector_link`.
    pub pen_mass_kg: f64,
    /// Effective position stiffness K_p (N·m / rad) per joint for droop compensation.
    pub kp_eff_nm_per_rad: [f64; DOF],
    /// Per-joint tunable scaling factor (0.0 disables, 1.0 = full nominal compensation).
    pub gain_scale: [f64; DOF],
    /// Safety clamp on position offset (radians) per joint.
    pub max_offset_rad: [f64; DOF],
}

impl Default for GravityCompConfig {
    fn default() -> Self {
        Self {
            pen_mass_kg: 0.015, // ~15 g marker pen
            // Nominal effective stiffness at Position P Gain = 1000 for XL430 / XL330
            kp_eff_nm_per_rad: [12.0, 10.0, 9.0, 5.5, 4.0],
            gain_scale: [0.0, 1.0, 1.0, 1.0, 0.5],
            max_offset_rad: [
                0.0,
                0.06, // ~3.4 deg max droop offset
                0.06,
                0.05,
                0.03,
            ],
        }
    }
}

/// Computes static gravity holding torque `tau_g[i]` (N·m) required by each motor
/// to counteract gravity at configuration `q` (radians).
///
/// Using potential energy U(q) = sum_k m_k * g * z_com_k(q),
/// tau_g[j] = dU / dq_j = sum_{k >= j} m_k * g * (a_j x (p_com_k - p_j))_z.
pub fn compute_gravity_torque(q: &[f64; DOF], pen_mass_kg: f64) -> [f64; DOF] {
    let (transforms, _) = forward_kinematics_all(q);

    // World-frame CoM positions for links 1..=5
    let mut com_world = [[0.0; 3]; DOF];
    for k in 0..DOF {
        com_world[k] = transforms[k].transform_point(LINK_INERTIALS[k].com_local);
    }
    let pen_world = transforms[4].transform_point(EE_ORIGIN);

    let mut tau = [0.0; DOF];
    for j in 0..DOF {
        let pj = transforms[j].p;
        let axis_w = transforms[j].rotate_vec(JOINT_AXES_LOCAL[j]);
        let mut sum = 0.0;
        for k in j..DOF {
            let r = [
                com_world[k][0] - pj[0],
                com_world[k][1] - pj[1],
                com_world[k][2] - pj[2],
            ];
            let dz_dq = axis_w[0] * r[1] - axis_w[1] * r[0];
            sum += LINK_INERTIALS[k].mass_kg * GRAVITY_G * dz_dq;
        }
        if pen_mass_kg > 0.0 {
            let r_pen = [
                pen_world[0] - pj[0],
                pen_world[1] - pj[1],
                pen_world[2] - pj[2],
            ];
            let dz_dq_pen = axis_w[0] * r_pen[1] - axis_w[1] * r_pen[0];
            sum += pen_mass_kg * GRAVITY_G * dz_dq_pen;
        }
        tau[j] = sum;
    }
    tau
}

/// Computes position-control droop compensation offset `delta_q` (radians) to add to target `q_d`.
pub fn compute_position_offset(q: &[f64; DOF], cfg: &GravityCompConfig) -> ([f64; DOF], [f64; DOF]) {
    let tau = compute_gravity_torque(q, cfg.pen_mass_kg);
    let mut dq = [0.0; DOF];
    for i in 0..DOF {
        if cfg.kp_eff_nm_per_rad[i] > 1e-6 && cfg.gain_scale[i] != 0.0 {
            let raw = cfg.gain_scale[i] * tau[i] / cfg.kp_eff_nm_per_rad[i];
            dq[i] = raw.clamp(-cfg.max_offset_rad[i], cfg.max_offset_rad[i]);
        }
    }
    (tau, dq)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::kinematics::inverse_kinematics_default;

    #[test]
    fn test_gravity_torque_matches_numerical_gradient_of_potential() {
        let q = inverse_kinematics_default([0.18, 0.03, 0.025]).unwrap();
        let pen_mass = 0.015;
        let tau = compute_gravity_torque(&q, pen_mass);

        let potential = |angles: &[f64; DOF]| -> f64 {
            let (ts, _) = forward_kinematics_all(angles);
            let mut u = 0.0;
            for k in 0..DOF {
                let p = ts[k].transform_point(LINK_INERTIALS[k].com_local);
                u += LINK_INERTIALS[k].mass_kg * GRAVITY_G * p[2];
            }
            let p_pen = ts[4].transform_point(EE_ORIGIN);
            u += pen_mass * GRAVITY_G * p_pen[2];
            u
        };

        let eps = 1e-6;
        for j in 0..DOF {
            let mut qp = q;
            let mut qm = q;
            qp[j] += eps;
            qm[j] -= eps;
            let num_tau = (potential(&qp) - potential(&qm)) / (2.0 * eps);
            assert!(
                (tau[j] - num_tau).abs() < 1e-6,
                "Joint {} gravity torque mismatch: analytic={:.6}, numeric={:.6}",
                j + 1,
                tau[j],
                num_tau
            );
        }
        // Joint 1 is vertical Z-axis -> gravity torque must be 0
        assert!(tau[0].abs() < 1e-9);
        // When arm reaches forward (+X), gravity pulls joints 2 & 3 downward (+q direction),
        // so counteracting torque tau_g[1], tau_g[2] must be negative (lifting upward).
        assert!(tau[1] < -0.1, "Expected negative lifting torque on joint2, got {}", tau[1]);
        assert!(tau[2] < -0.05, "Expected negative lifting torque on joint3, got {}", tau[2]);
    }
}
