//! Continuous C² Trajectory Generator (Natural Cubic Spline + S-Curve Time Scaling + Quintic Blending).
//!
//! Replaces point-to-point `MoveL` stop-and-go execution with continuous streaming references:
//!   `(q_d(t), qd_d(t), qdd_d(t), pen_down, phase)` at any arbitrary timestamp `t`.

use crate::kinematics::{inverse_kinematics_default, DOF};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MotionPhase {
    Idle,
    Approach,
    Landing,
    Drawing,
    Lift,
    ReturnHome,
}

#[derive(Debug, Clone, Copy)]
pub struct TrajectorySample {
    pub q: [f64; DOF],
    pub qd: [f64; DOF],
    pub qdd: [f64; DOF],
    pub pen_down: bool,
    pub phase: MotionPhase,
    pub progress: f64,
}

/// 1D Natural Cubic Spline segment on parameter `s in [s_i, s_{i+1}]`.
#[derive(Debug, Clone)]
struct CubicPoly {
    a: f64,
    b: f64,
    c: f64,
    d: f64,
}

impl CubicPoly {
    fn eval(&self, ds: f64) -> (f64, f64, f64) {
        let p = ((self.d * ds + self.c) * ds + self.b) * ds + self.a;
        let dp = (3.0 * self.d * ds + 2.0 * self.c) * ds + self.b;
        let ddp = 6.0 * self.d * ds + 2.0 * self.c;
        (p, dp, ddp)
    }
}

/// Multi-DOF Natural Cubic Spline parameterized by arc-length `s in [0, total_s]`.
#[derive(Debug, Clone)]
struct JointSpline {
    knots_s: Vec<f64>,
    polys: [Vec<CubicPoly>; DOF],
}

impl JointSpline {
    fn build(knots_s: Vec<f64>, waypoints: &[[f64; DOF]]) -> Self {
        let n = waypoints.len();
        assert!(n >= 2 && knots_s.len() == n);
        let m = n - 1;

        let mut polys: [Vec<CubicPoly>; DOF] = std::array::from_fn(|_| Vec::with_capacity(m));

        for dof in 0..DOF {
            if n == 2 {
                let h = (knots_s[1] - knots_s[0]).max(1e-9);
                let y0 = waypoints[0][dof];
                let y1 = waypoints[1][dof];
                polys[dof].push(CubicPoly {
                    a: y0,
                    b: (y1 - y0) / h,
                    c: 0.0,
                    d: 0.0,
                });
                continue;
            }

            // Thomas algorithm for natural cubic spline (c[0] = c[n-1] = 0)
            let mut h = vec![0.0; m];
            for i in 0..m {
                h[i] = (knots_s[i + 1] - knots_s[i]).max(1e-9);
            }
            let mut alpha = vec![0.0; n];
            for i in 1..m {
                let y_prev = waypoints[i - 1][dof];
                let y_curr = waypoints[i][dof];
                let y_next = waypoints[i + 1][dof];
                alpha[i] = (3.0 / h[i]) * (y_next - y_curr) - (3.0 / h[i - 1]) * (y_curr - y_prev);
            }

            let mut l = vec![1.0; n];
            let mut mu = vec![0.0; n];
            let mut z = vec![0.0; n];
            for i in 1..m {
                l[i] = 2.0 * (knots_s[i + 1] - knots_s[i - 1]) - h[i - 1] * mu[i - 1];
                mu[i] = h[i] / l[i];
                z[i] = (alpha[i] - h[i - 1] * z[i - 1]) / l[i];
            }

            let mut c = vec![0.0; n];
            for j in (0..m).rev() {
                c[j] = z[j] - mu[j] * c[j + 1];
            }

            for i in 0..m {
                let y0 = waypoints[i][dof];
                let y1 = waypoints[i + 1][dof];
                let b = (y1 - y0) / h[i] - h[i] * (c[i + 1] + 2.0 * c[i]) / 3.0;
                let d = (c[i + 1] - c[i]) / (3.0 * h[i]);
                polys[dof].push(CubicPoly {
                    a: y0,
                    b,
                    c: c[i],
                    d,
                });
            }
        }

        Self { knots_s, polys }
    }

    fn total_s(&self) -> f64 {
        *self.knots_s.last().unwrap_or(&0.0)
    }

    /// Evaluates `(q(s), dq/ds, d2q/ds2)` at arc-length `s`.
    fn eval(&self, s: f64) -> ([f64; DOF], [f64; DOF], [f64; DOF]) {
        let total = self.total_s();
        let sc = s.clamp(0.0, total);
        let idx = match self.knots_s.binary_search_by(|k| k.total_cmp(&sc)) {
            Ok(i) => i.min(self.knots_s.len() - 2),
            Err(i) => i.saturating_sub(1).min(self.knots_s.len() - 2),
        };
        let ds = sc - self.knots_s[idx];
        let mut q = [0.0; DOF];
        let mut dq = [0.0; DOF];
        let mut ddq = [0.0; DOF];
        for dof in 0..DOF {
            let (p, dp, ddp) = self.polys[dof][idx].eval(ds);
            q[dof] = p;
            dq[dof] = dp;
            ddq[dof] = ddp;
        }
        (q, dq, ddq)
    }
}

/// C²-continuous quintic time-scaling s(u) = 10u³ - 15u⁴ + 6u⁵ (zero vel & accel at endpoints).
/// Returns `(s_norm, ds_du, d2s_du2)` for `u in [0, 1]`.
fn quintic_scaling(u: f64) -> (f64, f64, f64) {
    let u = u.clamp(0.0, 1.0);
    let u2 = u * u;
    let u3 = u2 * u;
    let s = u3 * (10.0 - 15.0 * u + 6.0 * u2);
    let ds = 30.0 * u2 * (1.0 - 2.0 * u + u2);
    let d2s = 60.0 * u * (1.0 - 3.0 * u + 2.0 * u2);
    (s, ds, d2s)
}

/// S-curve (quintic-blended) time-scaling over total arc-length `L` with cruise speed `v_max`
/// and ramp time `t_ramp`. Guarantees C² continuity (continuous position, velocity, acceleration).
#[derive(Debug, Clone)]
struct SCurveProfile {
    length: f64,
    t_ramp: f64,
    t_cruise: f64,
    v_cruise: f64,
}

impl SCurveProfile {
    fn new(length: f64, v_max: f64, a_max: f64) -> Self {
        let length = length.max(1e-6);
        let v_max = v_max.max(1e-4);
        let a_max = a_max.max(1e-3);
        // For quintic velocity ramp, peak acceleration is 1.875 * v_cruise / t_ramp
        let mut t_ramp = (1.875 * v_max / a_max).max(0.15);
        // Distance covered during accel + decel ramps = v_cruise * t_ramp
        if v_max * t_ramp >= length {
            // Short stroke: pure smooth ramp-up & ramp-down (triangular S-curve)
            t_ramp = (1.875 * length / a_max).sqrt().max(0.2);
            let v_cruise = length / t_ramp;
            Self {
                length,
                t_ramp,
                t_cruise: 0.0,
                v_cruise,
            }
        } else {
            let t_cruise = (length - v_max * t_ramp) / v_max;
            Self {
                length,
                t_ramp,
                t_cruise,
                v_cruise: v_max,
            }
        }
    }

    fn duration(&self) -> f64 {
        2.0 * self.t_ramp + self.t_cruise
    }

    /// Returns `(s(t), s_dot(t), s_ddot(t))`.
    fn eval(&self, t: f64) -> (f64, f64, f64) {
        let total_t = self.duration();
        if t <= 0.0 {
            return (0.0, 0.0, 0.0);
        }
        if t >= total_t {
            return (self.length, 0.0, 0.0);
        }
        let tr = self.t_ramp;
        let vc = self.v_cruise;
        // Integral of quintic_scaling(u) from 0 to u:
        // int (10u³ - 15u⁴ + 6u⁵) du = 2.5u⁴ - 3u⁵ + u⁶ (equals 0.5 at u = 1)
        let ramp_dist = |u: f64| -> f64 {
            let u2 = u * u;
            let u4 = u2 * u2;
            u4 * (2.5 - 3.0 * u + u2)
        };

        if t < tr {
            let u = t / tr;
            let (s_n, ds_n, _) = quintic_scaling(u);
            let s = vc * tr * ramp_dist(u);
            let sd = vc * s_n;
            let sdd = (vc / tr) * ds_n;
            (s, sd, sdd)
        } else if t < tr + self.t_cruise {
            let dt = t - tr;
            let s = 0.5 * vc * tr + vc * dt;
            (s, vc, 0.0)
        } else {
            let u = (t - tr - self.t_cruise) / tr;
            let (s_n, ds_n, _) = quintic_scaling(u);
            // Velocity decreases from vc to 0 as vc * (1 - s_n)
            // Distance covered during decel: vc * tr * (u - ramp_dist(u))
            let s = 0.5 * vc * tr + vc * self.t_cruise + vc * tr * (u - ramp_dist(u));
            let sd = vc * (1.0 - s_n);
            let sdd = -(vc / tr) * ds_n;
            (s, sd, sdd)
        }
    }
}

/// A single continuous trajectory segment in time.
#[derive(Debug, Clone)]
enum Segment {
    /// Smooth C² quintic point-to-point blend in joint space (for approach, landing, lift, home).
    QuinticJoint {
        q0: [f64; DOF],
        q1: [f64; DOF],
        duration: f64,
        pen_down: bool,
        phase: MotionPhase,
    },
    /// Continuous C² spline stroke with S-curve arc-length time scaling.
    SplineStroke {
        spline: JointSpline,
        profile: SCurveProfile,
        pen_down: bool,
        phase: MotionPhase,
    },
}

impl Segment {
    fn duration(&self) -> f64 {
        match self {
            Segment::QuinticJoint { duration, .. } => *duration,
            Segment::SplineStroke { profile, .. } => profile.duration(),
        }
    }

    fn eval(&self, local_t: f64) -> TrajectorySample {
        match self {
            Segment::QuinticJoint {
                q0,
                q1,
                duration,
                pen_down,
                phase,
            } => {
                let d = duration.max(1e-6);
                let u = (local_t / d).clamp(0.0, 1.0);
                let (s, ds, d2s) = quintic_scaling(u);
                let mut q = [0.0; DOF];
                let mut qd = [0.0; DOF];
                let mut qdd = [0.0; DOF];
                for i in 0..DOF {
                    let dq = q1[i] - q0[i];
                    q[i] = q0[i] + dq * s;
                    qd[i] = dq * ds / d;
                    qdd[i] = dq * d2s / (d * d);
                }
                TrajectorySample {
                    q,
                    qd,
                    qdd,
                    pen_down: *pen_down,
                    phase: *phase,
                    progress: u,
                }
            }
            Segment::SplineStroke {
                spline,
                profile,
                pen_down,
                phase,
            } => {
                let (s, sd, sdd) = profile.eval(local_t);
                let (q, dq_ds, d2q_ds2) = spline.eval(s);
                let mut qd = [0.0; DOF];
                let mut qdd = [0.0; DOF];
                for i in 0..DOF {
                    // Chain rule:
                    // dq/dt = (dq/ds) * s_dot
                    // d²q/dt² = (d²q/ds²) * s_dot² + (dq/ds) * s_ddot
                    qd[i] = dq_ds[i] * sd;
                    qdd[i] = d2q_ds2[i] * sd * sd + dq_ds[i] * sdd;
                }
                TrajectorySample {
                    q,
                    qd,
                    qdd,
                    pen_down: *pen_down,
                    phase: *phase,
                    progress: (local_t / profile.duration().max(1e-6)).clamp(0.0, 1.0),
                }
            }
        }
    }
}

#[derive(Debug, Clone)]
pub struct TrajectoryConfig {
    pub hover_z: f64,
    pub home_xyz: [f64; 3],
    pub draw_speed_mps: f64,
    pub draw_accel_mps2: f64,
    pub approach_dur: f64,
    pub landing_dur: f64,
    pub lift_dur: f64,
    pub home_dur: f64,
}

impl Default for TrajectoryConfig {
    fn default() -> Self {
        Self {
            hover_z: 0.080,
            home_xyz: [0.124, 0.0, 0.081],
            draw_speed_mps: 0.045,  // 45 mm/s smooth continuous drawing
            draw_accel_mps2: 0.18,  // gentle acceleration for crisp lines
            approach_dur: 1.6,
            landing_dur: 0.8,
            lift_dur: 0.8,
            home_dur: 2.0,
        }
    }
}

/// Complete multi-stroke continuous mission trajectory.
#[derive(Debug, Clone)]
pub struct ContinuousTrajectory {
    segments: Vec<Segment>,
    start_times: Vec<f64>,
    total_duration: f64,
}

impl ContinuousTrajectory {
    /// Builds a continuous mission from Cartesian strokes `Vec<Vec<[x, y, z]>>`,
    /// starting smoothly from `start_q`.
    pub fn from_strokes(
        start_q: [f64; DOF],
        strokes_xyz: &[Vec<[f64; 3]>],
        cfg: &TrajectoryConfig,
    ) -> Result<Self, String> {
        let mut segments = Vec::new();
        let mut cur_q = start_q;

        for stroke in strokes_xyz {
            if stroke.len() < 2 {
                continue;
            }

            // Convert stroke waypoints to joint space via IK and compute Cartesian arc-length knots
            let mut knots_s = Vec::with_capacity(stroke.len());
            let mut q_pts = Vec::with_capacity(stroke.len());
            let mut acc_s = 0.0;
            for (idx, &xyz) in stroke.iter().enumerate() {
                if idx > 0 {
                    let prev = stroke[idx - 1];
                    let ds = ((xyz[0] - prev[0]).powi(2)
                        + (xyz[1] - prev[1]).powi(2)
                        + (xyz[2] - prev[2]).powi(2))
                    .sqrt();
                    if ds < 1e-6 {
                        continue; // deduplicate identical consecutive points for C² spline stability
                    }
                    acc_s += ds;
                }
                let q = inverse_kinematics_default(xyz)?;
                knots_s.push(acc_s);
                q_pts.push(q);
            }
            if q_pts.len() < 2 || acc_s < 1e-5 {
                continue;
            }

            let first_xyz = stroke[0];
            let last_xyz = *stroke.last().unwrap();
            let hover_start = [first_xyz[0], first_xyz[1], cfg.hover_z.max(first_xyz[2] + 0.025)];
            let hover_end = [last_xyz[0], last_xyz[1], cfg.hover_z.max(last_xyz[2] + 0.025)];
            let q_hover_start = inverse_kinematics_default(hover_start)?;
            let q_hover_end = inverse_kinematics_default(hover_end)?;

            // 1. Approach above stroke start
            segments.push(Segment::QuinticJoint {
                q0: cur_q,
                q1: q_hover_start,
                duration: cfg.approach_dur,
                pen_down: false,
                phase: MotionPhase::Approach,
            });
            // 2. Smooth pen landing
            segments.push(Segment::QuinticJoint {
                q0: q_hover_start,
                q1: q_pts[0],
                duration: cfg.landing_dur,
                pen_down: false,
                phase: MotionPhase::Landing,
            });
            // 2b. Brief settling dwell (0.25s) so mechanical vibration dies out before drawing
            segments.push(Segment::QuinticJoint {
                q0: q_pts[0],
                q1: q_pts[0],
                duration: 0.25,
                pen_down: false,
                phase: MotionPhase::Landing,
            });
            // 3. Continuous C² Spline drawing stroke
            let spline = JointSpline::build(knots_s, &q_pts);
            let profile = SCurveProfile::new(spline.total_s(), cfg.draw_speed_mps, cfg.draw_accel_mps2);
            segments.push(Segment::SplineStroke {
                spline,
                profile,
                pen_down: true,
                phase: MotionPhase::Drawing,
            });
            // 3b. Brief end-of-stroke settling dwell (0.20s) for crisp closing seam
            let q_end = *q_pts.last().unwrap();
            segments.push(Segment::QuinticJoint {
                q0: q_end,
                q1: q_end,
                duration: 0.20,
                pen_down: true,
                phase: MotionPhase::Drawing,
            });
            // 4. Smooth pen lift
            segments.push(Segment::QuinticJoint {
                q0: q_end,
                q1: q_hover_end,
                duration: cfg.lift_dur,
                pen_down: false,
                phase: MotionPhase::Lift,
            });

            cur_q = q_hover_end;
        }

        if segments.is_empty() {
            return Err("No valid strokes with >= 2 distinct points".to_string());
        }

        // 5. Return smoothly to Home
        let q_home = inverse_kinematics_default(cfg.home_xyz)?;
        segments.push(Segment::QuinticJoint {
            q0: cur_q,
            q1: q_home,
            duration: cfg.home_dur,
            pen_down: false,
            phase: MotionPhase::ReturnHome,
        });

        let mut start_times = Vec::with_capacity(segments.len());
        let mut t = 0.0;
        for seg in &segments {
            start_times.push(t);
            t += seg.duration();
        }

        Ok(Self {
            segments,
            start_times,
            total_duration: t,
        })
    }

    /// Builds a smooth single-segment C² quintic move from `start_q` to `cfg.home_xyz`.
    pub fn to_home(start_q: [f64; DOF], cfg: &TrajectoryConfig, duration: f64) -> Result<Self, String> {
        let q_home = inverse_kinematics_default(cfg.home_xyz)?;
        let dur = duration.max(0.5);
        let seg = Segment::QuinticJoint {
            q0: start_q,
            q1: q_home,
            duration: dur,
            pen_down: false,
            phase: MotionPhase::ReturnHome,
        };
        Ok(Self {
            segments: vec![seg],
            start_times: vec![0.0],
            total_duration: dur,
        })
    }

    pub fn total_duration(&self) -> f64 {
        self.total_duration
    }

    pub fn eval(&self, t: f64) -> TrajectorySample {
        let tc = t.clamp(0.0, self.total_duration);
        let idx = match self.start_times.binary_search_by(|st| st.total_cmp(&tc)) {
            Ok(i) => i.min(self.segments.len() - 1),
            Err(i) => i.saturating_sub(1).min(self.segments.len() - 1),
        };
        let local_t = tc - self.start_times[idx];
        let mut sample = self.segments[idx].eval(local_t);
        sample.progress = (tc / self.total_duration.max(1e-6)).clamp(0.0, 1.0);
        sample
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::kinematics::forward_kinematics;
    use std::f64::consts::TAU;

    #[test]
    fn test_continuous_circle_c2_smoothness_and_accuracy() {
        let cfg = TrajectoryConfig::default();
        let home_q = inverse_kinematics_default(cfg.home_xyz).unwrap();

        // Generate a 40 mm radius circle centered at (0.18, 0.0, 0.025)
        let n = 60;
        let stroke: Vec<[f64; 3]> = (0..=n)
            .map(|i| {
                let th = TAU * (i as f64) / (n as f64);
                [0.18 + 0.04 * th.cos(), 0.04 * th.sin(), 0.025]
            })
            .collect();

        let traj = ContinuousTrajectory::from_strokes(home_q, &[stroke], &cfg).unwrap();
        let dt = 0.002; // 500 Hz
        let steps = (traj.total_duration() / dt).ceil() as usize;

        let mut prev = traj.eval(0.0);
        let mut max_pos_jump = 0.0_f64;
        let mut max_vel_jump = 0.0_f64;
        let mut max_circle_err = 0.0_f64;

        for k in 1..=steps {
            let cur = traj.eval(k as f64 * dt);
            for j in 0..DOF {
                max_pos_jump = max_pos_jump.max((cur.q[j] - prev.q[j]).abs());
                max_vel_jump = max_vel_jump.max((cur.qd[j] - prev.qd[j]).abs());
            }
            if cur.pen_down {
                let p = forward_kinematics(&cur.q);
                let r = (p[0] - 0.18).hypot(p[1]);
                let err_r = (r - 0.04).abs();
                let err_z = (p[2] - 0.025).abs();
                max_circle_err = max_circle_err.max(err_r.hypot(err_z));
            }
            prev = cur;
        }

        // At 500 Hz, joint step and velocity step must be tiny (no discontinuities)
        assert!(max_pos_jump < 0.005, "Position jump too large: {}", max_pos_jump);
        assert!(max_vel_jump < 0.05, "Velocity jump too large: {}", max_vel_jump);
        // Continuous spline must trace the 40mm circle with sub-millimeter precision
        assert!(
            max_circle_err < 0.0005,
            "Circle tracking error too large: {:.3} mm",
            max_circle_err * 1000.0
        );
    }
}
