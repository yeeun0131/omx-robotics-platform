//! Mock OMX-F Physical Plant Simulator for pre-hardware verification.
//!
//! Models each joint's DYNAMIXEL internal position PD stiffness, viscous damping,
//! effective rotor+link inertia, and real URDF gravity load torque so that we can
//! quantitatively verify gravity droop compensation and PID-MPC tracking error (RMSE)
//! before touching physical hardware.

use crate::gravity::compute_gravity_torque;
use crate::kinematics::{DOF, JOINT_MAX, JOINT_MIN};

#[derive(Debug, Clone)]
pub struct MockPlantConfig {
    pub inertia: [f64; DOF],
    pub motor_kp: [f64; DOF],
    pub motor_kd: [f64; DOF],
    pub pen_mass_kg: f64,
    /// Sub-steps per control tick for numerical stability.
    pub substeps: usize,
}

impl Default for MockPlantConfig {
    fn default() -> Self {
        Self {
            inertia: [0.008, 0.012, 0.010, 0.004, 0.002],
            // Matches nominal XL430 / XL330 stiffness at Position P Gain = 1000
            motor_kp: [12.0, 10.0, 9.0, 5.5, 4.0],
            motor_kd: [0.65, 0.72, 0.62, 0.30, 0.18],
            pen_mass_kg: 0.015,
            substeps: 4,
        }
    }
}

pub struct MockPlant {
    cfg: MockPlantConfig,
    pub q: [f64; DOF],
    pub qd: [f64; DOF],
}

impl MockPlant {
    pub fn new(initial_q: [f64; DOF], cfg: MockPlantConfig) -> Self {
        Self {
            cfg,
            q: initial_q,
            qd: [0.0; DOF],
        }
    }

    /// Advances the simulated robot arm by `dt` seconds under motor position command `q_cmd`.
    ///
    /// Dynamics per joint:
    ///   I_j * qdd_j = K_p * (q_cmd_j - q_j) - K_d * qd_j - tau_g_j(q)
    /// Notice `-tau_g_j(q)` pulls the arm downward (since `tau_g` is the counteracting torque),
    /// causing realistic static gravity droop `q_eq = q_cmd - tau_g / K_p` when uncompensated!
    pub fn step(&mut self, q_cmd: &[f64; DOF], dt: f64) {
        let sub_dt = dt / (self.cfg.substeps as f64);
        for _ in 0..self.cfg.substeps {
            let tau_g = compute_gravity_torque(&self.q, self.cfg.pen_mass_kg);
            for j in 0..DOF {
                let tau_motor =
                    self.cfg.motor_kp[j] * (q_cmd[j] - self.q[j]) - self.cfg.motor_kd[j] * self.qd[j];
                // Gravity pulls in opposite direction of counteracting holding torque tau_g
                let tau_net = tau_motor - tau_g[j];
                let qdd = tau_net / self.cfg.inertia[j];
                self.qd[j] += qdd * sub_dt;
                self.q[j] = (self.q[j] + self.qd[j] * sub_dt).clamp(JOINT_MIN[j], JOINT_MAX[j]);
            }
        }
    }
}
