//! Stage 2 Benchmark Suite:
//! 1. Tracking RMSE & Max Error comparison (Open-Loop Baseline vs PID-MPC + GravityComp)
//!    across Circle, Square, and Star shapes on the Mock OMX-F physical plant.
//! 2. Real-time loop timing jitter (250 Hz & 500 Hz) & per-step compute time benchmark.

use crate::controller::{MpcPidConfig, MpcPidController};
use crate::kinematics::{forward_kinematics, inverse_kinematics_default};
use crate::sim::{MockPlant, MockPlantConfig};
use crate::trajectory::{ContinuousTrajectory, TrajectoryConfig};
use std::f64::consts::{PI, TAU};
use std::thread;
use std::time::{Duration, Instant};

#[derive(Debug, Clone)]
pub struct TrackingMetrics {
    pub shape_name: &'static str,
    pub baseline_rmse_mm: f64,
    pub baseline_max_mm: f64,
    pub mpc_pid_rmse_mm: f64,
    pub mpc_pid_max_mm: f64,
    pub avg_compute_us: f64,
    pub max_compute_us: f64,
}

#[derive(Debug, Clone)]
pub struct JitterMetrics {
    pub target_hz: u32,
    pub samples: usize,
    pub mean_period_ms: f64,
    pub mean_abs_jitter_ms: f64,
    pub p95_jitter_ms: f64,
    pub max_jitter_ms: f64,
    pub avg_compute_us: f64,
}

pub fn make_circle(cx: f64, cy: f64, r: f64, z: f64, n: usize) -> Vec<[f64; 3]> {
    (0..=n)
        .map(|i| {
            let th = TAU * (i as f64) / (n as f64);
            [cx + r * th.cos(), cy + r * th.sin(), z]
        })
        .collect()
}

pub fn make_square(cx: f64, cy: f64, half: f64, z: f64, pts_per_edge: usize) -> Vec<[f64; 3]> {
    let corners = [
        [cx - half, cy - half, z],
        [cx + half, cy - half, z],
        [cx + half, cy + half, z],
        [cx - half, cy + half, z],
        [cx - half, cy - half, z],
    ];
    let mut out = Vec::new();
    for edge in 0..4 {
        let a = corners[edge];
        let b = corners[edge + 1];
        for k in 0..pts_per_edge {
            let u = (k as f64) / (pts_per_edge as f64);
            out.push([a[0] + u * (b[0] - a[0]), a[1] + u * (b[1] - a[1]), z]);
        }
    }
    out.push(corners[0]);
    out
}

pub fn make_star(cx: f64, cy: f64, r_outer: f64, z: f64, pts_per_edge: usize) -> Vec<[f64; 3]> {
    let r_inner = r_outer * 0.42;
    let mut verts = Vec::with_capacity(11);
    for i in 0..=10 {
        let r = if i % 2 == 0 { r_outer } else { r_inner };
        let th = PI / 2.0 + (i as f64) * PI / 5.0;
        verts.push([cx + r * th.cos(), cy + r * th.sin(), z]);
    }
    let mut out = Vec::new();
    for edge in 0..10 {
        let a = verts[edge];
        let b = verts[edge + 1];
        for k in 0..pts_per_edge {
            let u = (k as f64) / (pts_per_edge as f64);
            out.push([a[0] + u * (b[0] - a[0]), a[1] + u * (b[1] - a[1]), z]);
        }
    }
    out.push(verts[0]);
    out
}

fn simulate_controller(
    traj: &ContinuousTrajectory,
    home_q: [f64; 5],
    ctrl_cfg: MpcPidConfig,
) -> (f64, f64, f64, f64) {
    let dt = ctrl_cfg.dt;
    let steps = (traj.total_duration() / dt).ceil() as usize;
    let mut plant = MockPlant::new(home_q, MockPlantConfig::default());
    let mut ctrl = MpcPidController::new(ctrl_cfg);

    let mut sq_err_sum = 0.0;
    let mut pen_samples = 0usize;
    let mut max_err_mm = 0.0_f64;
    let mut total_compute_ns = 0u128;
    let mut max_compute_ns = 0u128;

    for k in 0..=steps {
        let t = k as f64 * dt;
        let ref_s = traj.eval(t);

        let t0 = Instant::now();
        let out = ctrl.step(t, traj, &plant.q, Some(&plant.qd));
        let elapsed_ns = t0.elapsed().as_nanos();
        total_compute_ns += elapsed_ns;
        max_compute_ns = max_compute_ns.max(elapsed_ns);

        plant.step(&out.q_cmd, dt);

        if ref_s.pen_down {
            let p_ref = forward_kinematics(&ref_s.q);
            let p_act = forward_kinematics(&plant.q);
            let err_mm = ((p_act[0] - p_ref[0]).powi(2)
                + (p_act[1] - p_ref[1]).powi(2)
                + (p_act[2] - p_ref[2]).powi(2))
            .sqrt()
                * 1000.0;
            sq_err_sum += err_mm * err_mm;
            pen_samples += 1;
            max_err_mm = max_err_mm.max(err_mm);
        }
    }

    let rmse_mm = (sq_err_sum / (pen_samples.max(1) as f64)).sqrt();
    let avg_us = (total_compute_ns as f64) / ((steps as f64 + 1.0) * 1000.0);
    let max_us = (max_compute_ns as f64) / 1000.0;
    (rmse_mm, max_err_mm, avg_us, max_us)
}

pub fn run_tracking_benchmark(dt: f64) -> Vec<TrackingMetrics> {
    let t_cfg = TrajectoryConfig::default();
    let home_q = inverse_kinematics_default(t_cfg.home_xyz).unwrap();

    let shapes: [(&'static str, Vec<[f64; 3]>); 3] = [
        ("Circle (r=40mm)", make_circle(0.18, 0.0, 0.04, 0.025, 72)),
        ("Square (70mm)", make_square(0.18, 0.0, 0.035, 0.025, 18)),
        ("Star (r=42mm)", make_star(0.18, 0.0, 0.042, 0.025, 10)),
    ];

    let mut results = Vec::new();
    for (name, stroke) in shapes {
        let traj = ContinuousTrajectory::from_strokes(home_q, &[stroke], &t_cfg).unwrap();

        let mut base_cfg = MpcPidConfig::default();
        base_cfg.dt = dt;
        base_cfg.enable_mpc = false;
        base_cfg.enable_pid = false;
        base_cfg.enable_gravity_comp = false;
        let (b_rmse, b_max, _, _) = simulate_controller(&traj, home_q, base_cfg);

        let mut mpc_cfg = MpcPidConfig::default();
        mpc_cfg.dt = dt;
        let (m_rmse, m_max, avg_us, max_us) = simulate_controller(&traj, home_q, mpc_cfg);

        results.push(TrackingMetrics {
            shape_name: name,
            baseline_rmse_mm: b_rmse,
            baseline_max_mm: b_max,
            mpc_pid_rmse_mm: m_rmse,
            mpc_pid_max_mm: m_max,
            avg_compute_us: avg_us,
            max_compute_us: max_us,
        });
    }
    results
}

/// Runs a real wall-clock periodic loop at `target_hz` using hybrid sleep + spin-wait,
/// executing the full PID-MPC + gravity compensation control tick every cycle.
pub fn run_realtime_jitter_benchmark(target_hz: u32, duration_sec: f64) -> JitterMetrics {
    let dt = 1.0 / (target_hz as f64);
    let period = Duration::from_secs_f64(dt);
    let samples = (target_hz as f64 * duration_sec).round() as usize;

    let t_cfg = TrajectoryConfig::default();
    let home_q = inverse_kinematics_default(t_cfg.home_xyz).unwrap();
    let traj = ContinuousTrajectory::from_strokes(
        home_q,
        &[make_circle(0.18, 0.0, 0.04, 0.025, 72)],
        &t_cfg,
    )
    .unwrap();

    let mut ctrl_cfg = MpcPidConfig::default();
    ctrl_cfg.dt = dt;
    let mut ctrl = MpcPidController::new(ctrl_cfg);
    let mut plant = MockPlant::new(home_q, MockPlantConfig::default());

    let mut jitters_ms = Vec::with_capacity(samples);
    let mut periods_ms = Vec::with_capacity(samples);
    let mut compute_ns_sum = 0u128;

    let start = Instant::now();
    let mut prev_tick = start;
    let spin_guard = Duration::from_micros(250);

    for k in 1..=samples {
        let next_deadline = start + period.mul_f64(k as f64);
        // Hybrid sleep: OS sleep until 250 us before deadline, then spin for sub-ms precision
        loop {
            let now = Instant::now();
            if now >= next_deadline {
                break;
            }
            let rem = next_deadline - now;
            if rem > spin_guard {
                thread::sleep(rem - spin_guard);
            } else {
                std::hint::spin_loop();
            }
        }

        let tick_now = Instant::now();
        let actual_period_ms = (tick_now - prev_tick).as_secs_f64() * 1000.0;
        prev_tick = tick_now;
        periods_ms.push(actual_period_ms);
        jitters_ms.push((actual_period_ms - dt * 1000.0).abs());

        let t_sim = ((k as f64) * dt) % traj.total_duration();
        let c0 = Instant::now();
        let out = ctrl.step(t_sim, &traj, &plant.q, Some(&plant.qd));
        compute_ns_sum += c0.elapsed().as_nanos();
        plant.step(&out.q_cmd, dt);
    }

    jitters_ms.sort_by(|a, b| a.total_cmp(b));
    let mean_period_ms = periods_ms.iter().sum::<f64>() / (periods_ms.len() as f64);
    let mean_abs_jitter_ms = jitters_ms.iter().sum::<f64>() / (jitters_ms.len() as f64);
    let p95_idx = ((jitters_ms.len() as f64) * 0.95).floor() as usize;
    let p95_jitter_ms = jitters_ms[p95_idx.min(jitters_ms.len() - 1)];
    let max_jitter_ms = *jitters_ms.last().unwrap_or(&0.0);
    let avg_compute_us = (compute_ns_sum as f64) / ((samples as f64) * 1000.0);

    JitterMetrics {
        target_hz,
        samples,
        mean_period_ms,
        mean_abs_jitter_ms,
        p95_jitter_ms,
        max_jitter_ms,
        avg_compute_us,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_mpc_pid_dramatically_improves_tracking_rmse() {
        let metrics = run_tracking_benchmark(0.002);
        for m in &metrics {
            assert!(
                m.mpc_pid_rmse_mm < m.baseline_rmse_mm * 0.25,
                "{}: expected >4x RMSE reduction, got baseline={:.3}mm vs mpc+pid={:.3}mm",
                m.shape_name,
                m.baseline_rmse_mm,
                m.mpc_pid_rmse_mm
            );
            assert!(
                m.mpc_pid_rmse_mm < 1.0,
                "{}: expected sub-millimeter RMSE, got {:.3}mm",
                m.shape_name,
                m.mpc_pid_rmse_mm
            );
        }
    }
}
