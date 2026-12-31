//! Real-time UDP Daemon for OMX-F Rust Control Core.
//!
//! Runs a dedicated 250-500 Hz fixed-period control loop completely isolated from Python GIL:
//! - Receives joint states (`STATE ...`), stroke missions (`MISSION ...`), `ESTOP`, `RESUME`
//!   over non-blocking localhost UDP (`rx_port`, default 18701).
//! - Streams continuous `CMD` packets and rate-limited RAM `GAIN` updates to the ROS 2 bridge
//!   over localhost UDP (`tx_port`, default 18702).

use crate::controller::{MpcPidConfig, MpcPidController};
use crate::gravity::compute_position_offset;
use crate::kinematics::{forward_kinematics, inverse_kinematics_default, DOF, JOINT_MAX, JOINT_MIN};
use crate::soft_gain::{GainPhase, SoftGainScheduler};
use crate::trajectory::{ContinuousTrajectory, MotionPhase, TrajectoryConfig};
use std::fs::File;
use std::io::Write;
use std::net::UdpSocket;
use std::thread;
use std::time::{Duration, Instant};

/// Exports the full C² continuous spline + gravity droop compensation trajectory at 50 ms steps
/// to a local file (`t q0..q4 qd0..qd4`) so `omx_rt_bridge_node.py` can send it in ONE unbroken
/// JointTrajectory (zero mid-flight preemption ripple!).
/// Starts at `k=0` (`t=0`) with smooth gravity ramp-in to avoid initial step shock, and forces
/// zero terminal velocity (`qd = 0.0`) as required by ROS 2 Jazzy `JointTrajectoryController`.
fn export_full_trajectory(
    traj: &ContinuousTrajectory,
    ctrl_cfg: &MpcPidConfig,
    path: &str,
) -> Result<usize, String> {
    let mut f = File::create(path).map_err(|e| format!("create {} failed: {}", path, e))?;
    let total = traj.total_duration().max(0.1);
    let step = 0.050_f64; // 20 pts/sec smooth cubic spline knots
    let ramp_dur = 0.25_f64; // smoothstep gravity ramp-in duration (s)

    // Build strictly increasing timestamps ending at `total` (avoids duplicate {:.4} knots)
    let mut times: Vec<f64> = Vec::new();
    let mut t_cur = 0.0_f64;
    while t_cur + 1e-3 < total {
        times.push(t_cur);
        t_cur += step;
    }
    times.push(total);

    let last_idx = times.len() - 1;
    let mut count = 0usize;
    for (idx, &t) in times.iter().enumerate() {
        let s = traj.eval(t);
        let mut q = s.q;
        if ctrl_cfg.enable_gravity_comp {
            let u = (t / ramp_dur).clamp(0.0, 1.0);
            let ramp = u * u * (3.0 - 2.0 * u);
            let (_, dq_g) = compute_position_offset(&q, &ctrl_cfg.gravity_cfg);
            for j in 0..DOF {
                q[j] = (q[j] + dq_g[j] * ramp).clamp(JOINT_MIN[j], JOINT_MAX[j]);
            }
        }
        // Start and terminal points must have zero velocity (Jazzy rejects non-zero terminal vel)
        let qd = if idx == 0 || idx == last_idx { [0.0; DOF] } else { s.qd };
        writeln!(
            f,
            "{:.4} {:.6} {:.6} {:.6} {:.6} {:.6} {:.6} {:.6} {:.6} {:.6} {:.6}",
            t, q[0], q[1], q[2], q[3], q[4], qd[0], qd[1], qd[2], qd[3], qd[4]
        )
        .map_err(|e| format!("write failed: {}", e))?;
        count += 1;
    }
    Ok(count)
}

pub struct DaemonConfig {
    pub hz: u32,
    pub rx_port: u16,
    pub tx_port: u16,
    pub mock_hardware: bool,
}

impl Default for DaemonConfig {
    fn default() -> Self {
        Self {
            hz: 250,
            rx_port: 18701,
            tx_port: 18702,
            mock_hardware: true,
        }
    }
}

/// Parses `MISSION x,y,z;x,y,z|x,y,z;x,y,z` where `|` separates strokes and `;` separates waypoints.
fn parse_mission_strokes(payload: &str) -> Result<Vec<Vec<[f64; 3]>>, String> {
    let mut strokes = Vec::new();
    for stroke_str in payload.split('|') {
        let s = stroke_str.trim();
        if s.is_empty() {
            continue;
        }
        let mut pts = Vec::new();
        for pt_str in s.split(';') {
            let p = pt_str.trim();
            if p.is_empty() {
                continue;
            }
            let coords: Vec<f64> = p
                .split(',')
                .filter_map(|v| v.trim().parse::<f64>().ok())
                .collect();
            if coords.len() != 3 {
                return Err(format!("Invalid point '{}'", p));
            }
            pts.push([coords[0], coords[1], coords[2]]);
        }
        if pts.len() >= 2 {
            strokes.push(pts);
        }
    }
    if strokes.is_empty() {
        return Err("Mission contains no valid strokes".to_string());
    }
    Ok(strokes)
}

pub fn run_daemon(dcfg: DaemonConfig) -> Result<(), String> {
    let rx_addr = format!("127.0.0.1:{}", dcfg.rx_port);
    let tx_addr = format!("127.0.0.1:{}", dcfg.tx_port);

    let sock = UdpSocket::bind(&rx_addr).map_err(|e| format!("UDP bind {} failed: {}", rx_addr, e))?;
    sock.set_nonblocking(true)
        .map_err(|e| format!("set_nonblocking failed: {}", e))?;

    let dt = 1.0 / (dcfg.hz.max(50) as f64);
    let period = Duration::from_secs_f64(dt);
    let spin_guard = Duration::from_micros(250);

    let mut traj_cfg = TrajectoryConfig::default();
    let home_q = inverse_kinematics_default(traj_cfg.home_xyz)?;

    let mut ctrl_cfg = MpcPidConfig::default();
    ctrl_cfg.dt = dt;
    // ros2_control JointTrajectoryController has ~20ms loop/topic transport delay.
    // Keep outer-loop position gain strictly < 0.35 so discrete feedback never oscillates!
    if dcfg.mock_hardware {
        ctrl_cfg.pid_kp = [0.12, 0.12, 0.12, 0.12, 0.10];
        ctrl_cfg.pid_ki = [0.25, 0.25, 0.25, 0.25, 0.15];
        ctrl_cfg.pid_kd = [0.003, 0.003, 0.003, 0.003, 0.002];
        ctrl_cfg.kff_vel = [0.004, 0.004, 0.004, 0.004, 0.003];
        ctrl_cfg.kff_acc = [0.0; DOF];
        ctrl_cfg.pid_out_clamp = 0.03;
        ctrl_cfg.enable_gravity_comp = false; // Mock hardware has zero physical gravity droop
    } else {
        // Real OMX-F motors already run strong internal PID (P=1000, I=1000, D=1200).
        // Keep outer-loop PID very gentle so inner & outer loops never fight each other!
        ctrl_cfg.pid_kp = [0.04, 0.05, 0.05, 0.04, 0.03];
        ctrl_cfg.pid_ki = [0.08, 0.12, 0.12, 0.08, 0.05];
        ctrl_cfg.pid_kd = [0.002, 0.003, 0.003, 0.002, 0.001];
        ctrl_cfg.kff_vel = [0.006, 0.008, 0.008, 0.006, 0.004];
        ctrl_cfg.kff_acc = [0.0; DOF];
        ctrl_cfg.pid_out_clamp = 0.025;
        ctrl_cfg.enable_gravity_comp = true;
        ctrl_cfg.gravity_cfg.gain_scale = [0.0, 0.45, 0.45, 0.40, 0.15];
    }
    let base_ctrl_cfg = ctrl_cfg.clone();
    let mut ctrl = MpcPidController::new(ctrl_cfg);
    // 4 Hz soft-gain ramp updates (applied torque-safely in Rust PID-MPC + telemetry)
    let mut gain_sched = SoftGainScheduler::new(0.45, 4.0);

    let mut q_meas = home_q;
    let mut qd_meas: Option<[f64; DOF]> = None;
    let mut has_state = false;
    let mut estop = false;

    let mut active_traj: Option<ContinuousTrajectory> = None;
    let mut queued_strokes: Option<Vec<Vec<[f64; 3]>>> = None;
    let mut mission_elapsed = 0.0_f64;
    let mut prev_phase = MotionPhase::Idle;
    let mut smooth_corr = [0.0; DOF]; // low-pass filtered correction (anti-jitter)

    let mut buf = [0u8; 65535];
    let start = Instant::now();
    let mut prev_tick = start;
    let mut tick_idx: u64 = 0;

    // Emit initial READY message
    let _ = sock.send_to(
        format!("READY hz={} rx={} tx={}\n", dcfg.hz, dcfg.rx_port, dcfg.tx_port).as_bytes(),
        &tx_addr,
    );
    eprintln!(
        "[omx_rt_ctrl] Daemon running at {} Hz (UDP rx={}, tx={})",
        dcfg.hz, dcfg.rx_port, dcfg.tx_port
    );

    loop {
        tick_idx += 1;
        let next_deadline = start + period.mul_f64(tick_idx as f64);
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
        let actual_period_us = (tick_now - prev_tick).as_secs_f64() * 1e6;
        let jitter_us = (actual_period_us - dt * 1e6).abs();
        prev_tick = tick_now;

        // 1. Drain all incoming UDP packets (non-blocking)
        loop {
            match sock.recv_from(&mut buf) {
                Ok((n, _)) => {
                    if let Ok(text) = std::str::from_utf8(&buf[..n]) {
                        for raw_line in text.lines() {
                            let line = raw_line.trim();
                            if line.is_empty() {
                                continue;
                            }
                            if let Some(rest) = line.strip_prefix("STATE ") {
                                let vals: Vec<f64> = rest
                                    .split_whitespace()
                                    .filter_map(|v| v.parse::<f64>().ok())
                                    .collect();
                                if vals.len() >= DOF {
                                    for j in 0..DOF {
                                        q_meas[j] = vals[j];
                                    }
                                    has_state = true;
                                    if vals.len() >= 2 * DOF {
                                        let mut v = [0.0; DOF];
                                        for j in 0..DOF {
                                            v[j] = vals[DOF + j];
                                        }
                                        qd_meas = Some(v);
                                    } else {
                                        qd_meas = None;
                                    }
                                }
                            } else if let Some(rest) = line.strip_prefix("MISSION ") {
                                if estop {
                                    let _ = sock.send_to(b"LOG WARN Mission ignored: E-Stop active\n", &tx_addr);
                                    continue;
                                }
                                match parse_mission_strokes(rest) {
                                    Ok(strokes) => {
                                        if active_traj.is_some() {
                                            queued_strokes = Some(strokes);
                                            let _ = sock.send_to(b"LOG INFO Mission queued\n", &tx_addr);
                                        } else {
                                            let start_q = if has_state { q_meas } else { home_q };
                                            match ContinuousTrajectory::from_strokes(start_q, &strokes, &traj_cfg) {
                                                Ok(t) => {
                                                    let dur = t.total_duration();
                                                    let path = "/tmp/omx_rt_fulltraj.txt";
                                                    if let Ok(npts) = export_full_trajectory(&t, &base_ctrl_cfg, path) {
                                                        let _ = sock.send_to(
                                                            format!("FULLTRAJ {}\n", path).as_bytes(),
                                                            &tx_addr,
                                                        );
                                                        let _ = sock.send_to(
                                                            format!("LOG OK Full continuous spline dispatched ({} pts, {:.2}s)\n", npts, dur).as_bytes(),
                                                            &tx_addr,
                                                        );
                                                    }
                                                    active_traj = Some(t);
                                                    mission_elapsed = 0.0;
                                                    ctrl.reset();
                                                }
                                                Err(err) => {
                                                    let _ = sock.send_to(
                                                        format!("LOG ERR Trajectory rejected: {}\n", err).as_bytes(),
                                                        &tx_addr,
                                                    );
                                                }
                                            }
                                        }
                                    }
                                    Err(err) => {
                                        let _ = sock.send_to(
                                            format!("LOG ERR Mission parse error: {}\n", err).as_bytes(),
                                            &tx_addr,
                                        );
                                    }
                                }
                            } else if let Some(rest) = line.strip_prefix("SPEED ") {
                                if let Ok(v) = rest.trim().parse::<f64>() {
                                    let spd = v.clamp(0.010, 0.150);
                                    traj_cfg.draw_speed_mps = spd;
                                    traj_cfg.draw_accel_mps2 = (spd * 4.0).clamp(0.06, 0.60);
                                    let _ = sock.send_to(
                                        format!("LOG OK Draw speed updated: {:.0} mm/s\n", spd * 1000.0).as_bytes(),
                                        &tx_addr,
                                    );
                                }
                            } else if line == "HOME" {
                                if estop {
                                    let _ = sock.send_to(b"LOG WARN HOME ignored: E-Stop active\n", &tx_addr);
                                    continue;
                                }
                                if active_traj.is_none() {
                                    let start_q = if has_state { q_meas } else { home_q };
                                    if let Ok(t) = ContinuousTrajectory::to_home(start_q, &traj_cfg, 5.0) {
                                        let path = "/tmp/omx_rt_fulltraj.txt";
                                        if let Ok(npts) = export_full_trajectory(&t, &base_ctrl_cfg, path) {
                                            let _ = sock.send_to(format!("FULLTRAJ {}\n", path).as_bytes(), &tx_addr);
                                            let _ = sock.send_to(
                                                format!("LOG OK Auto-homing smoothly ({} pts, 5.0s)\n", npts).as_bytes(),
                                                &tx_addr,
                                            );
                                        }
                                        active_traj = Some(t);
                                        mission_elapsed = 0.0;
                                        ctrl.reset();
                                    }
                                }
                            } else if line == "ESTOP" {
                                estop = true;
                                active_traj = None;
                                queued_strokes = None;
                                gain_sched.set_phase(GainPhase::EStop);
                                let _ = sock.send_to(b"STATUS 0 0 ESTOP\n", &tx_addr);
                                let _ = sock.send_to(b"LOG WARN E-Stop engaged in Rust RT core\n", &tx_addr);
                            } else if line == "RESUME" {
                                estop = false;
                                gain_sched.set_phase(GainPhase::Idle);
                                let _ = sock.send_to(b"LOG OK E-Stop cleared in Rust RT core\n", &tx_addr);
                            } else if line == "QUIT" {
                                eprintln!("[omx_rt_ctrl] Shutdown requested via UDP");
                                return Ok(());
                            }
                        }
                    }
                }
                Err(ref e) if e.kind() == std::io::ErrorKind::WouldBlock => break,
                Err(_) => break,
            }
        }

        // 2. Execute real-time control step if a continuous mission is active
        if !estop {
            if let Some(ref traj) = active_traj {
                let sample = traj.eval(mission_elapsed);
                // Reset PID integral when transitioning from LANDING to DRAWING to prevent start-tail jump
                if sample.phase == MotionPhase::Drawing && prev_phase != MotionPhase::Drawing {
                    ctrl.reset_integral();
                }
                prev_phase = sample.phase;

                gain_sched.set_phase(GainPhase::from(sample.phase));
                let prof = gain_sched.current_profile();
                ctrl.set_soft_gain_scale(&base_ctrl_cfg, prof.pos_p / 1000.0, prof.pos_d / 600.0);

                let out = ctrl.step(mission_elapsed, traj, &q_meas, qd_meas.as_ref());

                // Compute instant 3D tracking error (mm) for live telemetry
                let p_ref = forward_kinematics(&sample.q);
                let p_act = forward_kinematics(&q_meas);
                let err_mm = ((p_act[0] - p_ref[0]).powi(2)
                    + (p_act[1] - p_ref[1]).powi(2)
                    + (p_act[2] - p_ref[2]).powi(2))
                .sqrt()
                    * 1000.0;

                // Emit lightweight 250 Hz telemetry & pen_down sync (no mid-flight trajectory overwrite!)
                let msg = format!(
                    "SYNC {} {} {:.4} {:.3} {:.1}\n",
                    if sample.pen_down { 1 } else { 0 },
                    GainPhase::from(sample.phase).as_str(),
                    sample.progress,
                    err_mm,
                    jitter_us
                );
                let _ = sock.send_to(msg.as_bytes(), &tx_addr);

                mission_elapsed += dt;
                if mission_elapsed >= traj.total_duration() {
                    active_traj = None;
                    gain_sched.set_phase(GainPhase::Idle);
                    let _ = sock.send_to(b"STATUS 0 0 IDLE\n", &tx_addr);
                    let _ = sock.send_to(b"LOG OK Continuous spline mission finished\n", &tx_addr);

                    // Start queued mission if any
                    if let Some(next_strokes) = queued_strokes.take() {
                        let start_q = if has_state { q_meas } else { home_q };
                        if let Ok(t) = ContinuousTrajectory::from_strokes(start_q, &next_strokes, &traj_cfg) {
                            let path = "/tmp/omx_rt_fulltraj.txt";
                            if export_full_trajectory(&t, &base_ctrl_cfg, path).is_ok() {
                                let _ = sock.send_to(format!("FULLTRAJ {}\n", path).as_bytes(), &tx_addr);
                            }
                            active_traj = Some(t);
                            mission_elapsed = 0.0;
                            ctrl.reset();
                        }
                    }
                }
            } else {
                gain_sched.set_phase(GainPhase::from(MotionPhase::Idle));
            }
        }

        // 3. Soft-gain scheduler update (rate-limited to ~12 Hz, only on value change)
        if let Some((phase, vals)) = gain_sched.update(dt) {
            let gmsg = format!(
                "GAIN {} {} {} {} {} {} {} {} {}\n",
                vals[0], vals[1], vals[2], vals[3], vals[4], vals[5], vals[6], vals[7], phase.as_str()
            );
            let _ = sock.send_to(gmsg.as_bytes(), &tx_addr);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::fs;

    #[test]
    fn export_full_trajectory_starts_at_zero_and_has_zero_terminal_velocity() {
        let traj_cfg = TrajectoryConfig::default();
        let home_q = [0.0, -0.45, 0.35, 1.40, 0.0];
        let strokes = vec![vec![[0.14, -0.02, 0.025], [0.16, 0.02, 0.025]]];
        let traj = ContinuousTrajectory::from_strokes(home_q, &strokes, &traj_cfg)
            .expect("valid test stroke trajectory");
        let mut cfg = MpcPidConfig::default();
        cfg.enable_gravity_comp = true;

        let path = "/tmp/test_omx_rt_fulltraj_unit.txt";
        let count = export_full_trajectory(&traj, &cfg, path).expect("export succeeds");
        assert!(count >= 3, "expected at least 3 trajectory knots");

        let content = fs::read_to_string(path).expect("read exported file");
        let _ = fs::remove_file(path);
        let lines: Vec<&str> = content.lines().collect();
        assert_eq!(lines.len(), count);

        // First knot: t == 0.0, zero velocity, zero gravity offset ramp
        let first: Vec<f64> = lines[0]
            .split_whitespace()
            .map(|s| s.parse::<f64>().unwrap())
            .collect();
        assert_eq!(first.len(), 11);
        assert!(first[0].abs() < 1e-6, "first knot must start at t=0");
        let s0 = traj.eval(0.0);
        for j in 0..DOF {
            assert!(
                (first[1 + j] - s0.q[j]).abs() < 1e-5,
                "t=0 must have zero gravity ramp-in step on joint {}",
                j
            );
            assert!(first[6 + j].abs() < 1e-9, "t=0 velocity must be 0");
        }

        // Terminal knot: strictly zero velocity for ROS 2 Jazzy compatibility
        let last: Vec<f64> = lines[lines.len() - 1]
            .split_whitespace()
            .map(|s| s.parse::<f64>().unwrap())
            .collect();
        assert_eq!(last.len(), 11);
        for j in 0..DOF {
            assert!(last[6 + j].abs() < 1e-9, "terminal velocity must be 0");
        }
    }
}
