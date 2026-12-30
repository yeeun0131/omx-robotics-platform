//! Cascaded Receding-Horizon QP MPC + Anti-Windup PID + Gravity Compensation Controller.
//!
//! Architecture per control tick (250-500 Hz):
//! 1. Upstream MPC looks ahead `N` steps along the continuous spline trajectory `(q_d, qd_d)`,
//!    solving a box-constrained QP via warm-started projected gradient descent subject to
//!    joint position, velocity, and acceleration/jerk limits.
//! 2. Downstream Anti-Windup PID corrects residual tracking error against `q_mpc`.
//! 3. Analytical URDF gravity droop offset `delta_q_g(q_meas)` is added as feedforward.

use crate::gravity::{compute_position_offset, GravityCompConfig};
use crate::kinematics::{DOF, JOINT_MAX, JOINT_MIN};
use crate::trajectory::ContinuousTrajectory;

#[derive(Debug, Clone)]
pub struct MpcPidConfig {
    /// Control loop timestep (s), e.g. 0.002 (500 Hz) or 0.004 (250 Hz).
    pub dt: f64,
    /// Prediction horizon steps (N).
    pub horizon: usize,
    /// Number of projected-gradient iterations per tick (warm-started).
    pub qp_iters: usize,
    /// Prediction step size for MPC lookahead (can be >= dt for wider lookahead).
    pub mpc_dt: f64,
    /// MPC cost weights: position, velocity, acceleration, jerk (delta-u).
    pub w_pos: f64,
    pub w_vel: f64,
    pub w_acc: f64,
    pub w_jerk: f64,
    /// Kinematic constraints per joint.
    pub v_max: [f64; DOF],
    pub a_max: [f64; DOF],
    /// Feedforward gains matching DYNAMIXEL velocity/acceleration damping compensation.
    pub kff_vel: [f64; DOF],
    pub kff_acc: [f64; DOF],
    /// Downstream PID gains (operating on position error -> position correction).
    pub pid_kp: [f64; DOF],
    pub pid_ki: [f64; DOF],
    pub pid_kd: [f64; DOF],
    pub integral_clamp: f64,
    pub pid_out_clamp: f64,
    /// Enable flags for A/B ablation benchmarks.
    pub enable_mpc: bool,
    pub enable_pid: bool,
    pub enable_gravity_comp: bool,
    pub gravity_cfg: GravityCompConfig,
}

impl Default for MpcPidConfig {
    fn default() -> Self {
        Self {
            dt: 0.002,       // 500 Hz
            horizon: 10,     // 10-step lookahead
            qp_iters: 8,     // fast warm-started projected gradient (< 20 us total)
            mpc_dt: 0.006,   // 60 ms lookahead window
            w_pos: 200.0,
            w_vel: 12.0,
            w_acc: 0.04,
            w_jerk: 0.10,
            v_max: [2.2, 2.0, 2.0, 2.5, 3.0],
            a_max: [8.0, 7.0, 7.0, 9.0, 10.0],
            // Velocity & acceleration feedforward (compensates motor damping Kd/Kp & inertia I/Kp)
            kff_vel: [0.050, 0.068, 0.065, 0.050, 0.040],
            kff_acc: [0.0006, 0.0010, 0.0009, 0.0006, 0.0004],
            pid_kp: [0.85, 1.10, 1.10, 0.95, 0.70],
            pid_ki: [4.5, 6.0, 6.0, 5.0, 3.0],
            pid_kd: [0.025, 0.032, 0.030, 0.022, 0.015],
            integral_clamp: 0.08,
            pid_out_clamp: 0.12,
            enable_mpc: true,
            enable_pid: true,
            enable_gravity_comp: true,
            gravity_cfg: GravityCompConfig::default(),
        }
    }
}

#[derive(Debug, Clone, Copy)]
pub struct ControlOutput {
    pub q_cmd: [f64; DOF],
    pub q_mpc: [f64; DOF],
    pub dq_pid: [f64; DOF],
    pub dq_grav: [f64; DOF],
    pub tau_grav: [f64; DOF],
}

pub struct MpcPidController {
    cfg: MpcPidConfig,
    /// Warm-started optimal acceleration sequences u[dof][k], k = 0..horizon.
    u_plan: [Vec<f64>; DOF],
    prev_u0: [f64; DOF],
    integral_err: [f64; DOF],
    prev_q_meas: Option<[f64; DOF]>,
    est_vel: [f64; DOF],
}

impl MpcPidController {
    pub fn new(cfg: MpcPidConfig) -> Self {
        let h = cfg.horizon.max(1);
        let u_plan = std::array::from_fn(|_| vec![0.0; h]);
        Self {
            cfg,
            u_plan,
            prev_u0: [0.0; DOF],
            integral_err: [0.0; DOF],
            prev_q_meas: None,
            est_vel: [0.0; DOF],
        }
    }

    pub fn reset(&mut self) {
        for j in 0..DOF {
            self.u_plan[j].fill(0.0);
        }
        self.prev_u0 = [0.0; DOF];
        self.integral_err = [0.0; DOF];
        self.prev_q_meas = None;
        self.est_vel = [0.0; DOF];
    }

    /// Clears accumulated PID integral (used at LANDING -> DRAWING transition to prevent start-tail jump).
    pub fn reset_integral(&mut self) {
        self.integral_err = [0.0; DOF];
    }

    pub fn config(&self) -> &MpcPidConfig {
        &self.cfg
    }

    /// Dynamically scales software PID & feedforward stiffness (0.3..1.2) for torque-safe soft-gain scheduling.
    pub fn set_soft_gain_scale(&mut self, base_cfg: &MpcPidConfig, p_scale: f64, d_scale: f64) {
        let ps = p_scale.clamp(0.35, 1.25);
        let ds = d_scale.clamp(0.50, 1.80);
        for j in 0..DOF {
            self.cfg.pid_kp[j] = base_cfg.pid_kp[j] * ps;
            self.cfg.pid_ki[j] = base_cfg.pid_ki[j] * ps;
            self.cfg.pid_kd[j] = base_cfg.pid_kd[j] * ds;
            self.cfg.kff_vel[j] = base_cfg.kff_vel[j] * ps;
        }
    }

    /// Computes one real-time control step given current time `t`, continuous trajectory,
    /// and measured joint state `(q_meas, qd_meas_opt)`.
    pub fn step(
        &mut self,
        t: f64,
        traj: &ContinuousTrajectory,
        q_meas: &[f64; DOF],
        qd_meas_opt: Option<&[f64; DOF]>,
    ) -> ControlOutput {
        let dt = self.cfg.dt.max(1e-5);

        // Estimate joint velocity if encoder velocity is not supplied
        let qd_meas = if let Some(v) = qd_meas_opt {
            *v
        } else if let Some(prev) = self.prev_q_meas {
            let mut v = [0.0; DOF];
            for j in 0..DOF {
                let raw = (q_meas[j] - prev[j]) / dt;
                // Gentle low-pass filter to avoid derivative noise
                self.est_vel[j] = 0.7 * self.est_vel[j] + 0.3 * raw;
                v[j] = self.est_vel[j];
            }
            v
        } else {
            [0.0; DOF]
        };
        self.prev_q_meas = Some(*q_meas);

        let cur_ref = traj.eval(t);
        let next_ref = traj.eval(t + dt);

        // 1. Upstream Receding-Horizon QP MPC (per joint, lookahead N steps)
        let mut q_mpc = next_ref.q;
        let mut qd_mpc = next_ref.qd;
        let mut u_mpc = next_ref.qdd;

        if self.cfg.enable_mpc {
            let h = self.cfg.horizon;
            let h_dt = self.cfg.mpc_dt;

            // Sample lookahead reference along the continuous spline
            let mut ref_q = [[0.0; DOF]; 16];
            let mut ref_v = [[0.0; DOF]; 16];
            let n_steps = h.min(16);
            for k in 0..n_steps {
                let s = traj.eval(t + (k as f64 + 1.0) * h_dt);
                ref_q[k] = s.q;
                ref_v[k] = s.qd;
            }

            // Analytical Lipschitz step size for projected gradient descent
            // Max curvature scales roughly with w_pos * (N*h_dt^2)^2 + w_vel * (N*h_dt)^2 + w_acc + 4*w_jerk
            let step_alpha = 1.0
                / (self.cfg.w_pos * (n_steps as f64 * h_dt * h_dt).powi(2) * (n_steps as f64)
                    + self.cfg.w_vel * (n_steps as f64 * h_dt).powi(2) * (n_steps as f64)
                    + self.cfg.w_acc
                    + 4.0 * self.cfg.w_jerk
                    + 1e-6);

            for j in 0..DOF {
                // Warm-start: shift previous control horizon left by 1
                let u = &mut self.u_plan[j];
                for k in 0..(n_steps - 1) {
                    u[k] = u[k + 1];
                }
                u[n_steps - 1] = cur_ref.qdd[j].clamp(-self.cfg.a_max[j], self.cfg.a_max[j]);

                let a_lim = self.cfg.a_max[j];
                let v_lim = self.cfg.v_max[j];
                let q_lo = JOINT_MIN[j];
                let q_hi = JOINT_MAX[j];

                // Stack-allocated forward rollout arrays (zero heap allocation in RT loop!)
                let mut pq = [0.0; 17];
                let mut pv = [0.0; 17];
                let mut grad = [0.0; 16];

                for _ in 0..self.cfg.qp_iters {
                    // Forward rollout of double-integrator dynamics
                    pq[0] = q_meas[j];
                    pv[0] = qd_meas[j];
                    for k in 0..n_steps {
                        let uk = u[k];
                        pv[k + 1] = (pv[k] + uk * h_dt).clamp(-v_lim, v_lim);
                        pq[k + 1] = (pq[k] + pv[k] * h_dt + 0.5 * uk * h_dt * h_dt).clamp(q_lo, q_hi);
                    }

                    // Backward adjoint (costate) pass for exact gradient dJ/du_k in O(N)
                    let mut lam_q = 0.0;
                    let mut lam_v = 0.0;
                    for k in (0..n_steps).rev() {
                        lam_q += 2.0 * self.cfg.w_pos * (pq[k + 1] - ref_q[k][j]);
                        lam_v += 2.0 * self.cfg.w_vel * (pv[k + 1] - ref_v[k][j]);

                        let prev_u = if k == 0 { self.prev_u0[j] } else { u[k - 1] };
                        let jerk_grad = 2.0 * self.cfg.w_jerk * (u[k] - prev_u)
                            - if k + 1 < n_steps {
                                2.0 * self.cfg.w_jerk * (u[k + 1] - u[k])
                            } else {
                                0.0
                            };

                        grad[k] = 0.5 * h_dt * h_dt * lam_q
                            + h_dt * lam_v
                            + 2.0 * self.cfg.w_acc * u[k]
                            + jerk_grad;

                        // Propagate costates backward through x_{k+1} = A x_k + B u_k
                        lam_v += h_dt * lam_q;
                    }

                    // Projected gradient step
                    for k in 0..n_steps {
                        u[k] = (u[k] - step_alpha * grad[k]).clamp(-a_lim, a_lim);
                    }
                }

                let u0 = u[0];
                self.prev_u0[j] = u0;
                u_mpc[j] = u0;

                // Use MPC optimal acceleration to compute predictive velocity/position target
                // combining spline reference with MPC dynamic lead compensation
                let v_pred = (qd_meas[j] + u0 * h_dt).clamp(-v_lim, v_lim);
                qd_mpc[j] = 0.25 * v_pred + 0.75 * next_ref.qd[j];
                q_mpc[j] = (next_ref.q[j]
                    + self.cfg.kff_vel[j] * qd_mpc[j]
                    + self.cfg.kff_acc[j] * u_mpc[j])
                    .clamp(q_lo, q_hi);
            }
        }

        // 2. Downstream Anti-Windup PID (tracks exact spline reference next_ref.q)
        let mut dq_pid = [0.0; DOF];
        if self.cfg.enable_pid {
            for j in 0..DOF {
                let err = next_ref.q[j] - q_meas[j];
                let derr = next_ref.qd[j] - qd_meas[j];
                self.integral_err[j] = (self.integral_err[j] + err * dt)
                    .clamp(-self.cfg.integral_clamp, self.cfg.integral_clamp);
                let raw = self.cfg.pid_kp[j] * err
                    + self.cfg.pid_ki[j] * self.integral_err[j]
                    + self.cfg.pid_kd[j] * derr;
                dq_pid[j] = raw.clamp(-self.cfg.pid_out_clamp, self.cfg.pid_out_clamp);
            }
        }

        // 3. Analytical URDF Gravity Compensation Offset
        let (tau_grav, dq_grav) = if self.cfg.enable_gravity_comp {
            compute_position_offset(q_meas, &self.cfg.gravity_cfg)
        } else {
            ([0.0; DOF], [0.0; DOF])
        };

        // 4. Final Safe Joint Position Command
        let mut q_cmd = [0.0; DOF];
        for j in 0..DOF {
            q_cmd[j] = (q_mpc[j] + dq_pid[j] + dq_grav[j]).clamp(JOINT_MIN[j], JOINT_MAX[j]);
        }

        ControlOutput {
            q_cmd,
            q_mpc,
            dq_pid,
            dq_grav,
            tau_grav,
        }
    }
}
