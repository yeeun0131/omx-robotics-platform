use omx_rt_ctrl::benchmark::{run_realtime_jitter_benchmark, run_tracking_benchmark};
use omx_rt_ctrl::daemon::{run_daemon, DaemonConfig};
use std::env;

fn run_benchmark_cli() {
    println!("=== OMX-F Rust Core Benchmark (PID-MPC + GravityComp @ 500 Hz) ===\n");

    let tracking = run_tracking_benchmark(0.002);
    println!(
        "{:<18} | {:>11} | {:>11} | {:>11} | {:>11} | {:>10}",
        "Shape", "Base RMSE", "MPC+PID RMSE", "Base Max", "MPC+PID Max", "Step Time"
    );
    println!("{}", "-".repeat(86));
    for m in &tracking {
        println!(
            "{:<18} | {:>8.3} mm | {:>9.3} mm | {:>8.3} mm | {:>8.3} mm | {:>7.2} us",
            m.shape_name,
            m.baseline_rmse_mm,
            m.mpc_pid_rmse_mm,
            m.baseline_max_mm,
            m.mpc_pid_max_mm,
            m.avg_compute_us
        );
    }

    println!("\n=== Real-Time Loop Period Jitter Benchmark (Wall-Clock, 1.0 s each) ===\n");
    println!(
        "{:<10} | {:>10} | {:>11} | {:>11} | {:>11} | {:>11}",
        "Rate", "Mean Period", "Mean Jitter", "P95 Jitter", "Max Jitter", "Compute/Step"
    );
    println!("{}", "-".repeat(78));
    for hz in [250u32, 500u32] {
        let j = run_realtime_jitter_benchmark(hz, 1.0);
        println!(
            "{:<10} | {:>7.4} ms | {:>8.4} ms | {:>8.4} ms | {:>8.4} ms | {:>8.2} us",
            format!("{} Hz", j.target_hz),
            j.mean_period_ms,
            j.mean_abs_jitter_ms,
            j.p95_jitter_ms,
            j.max_jitter_ms,
            j.avg_compute_us
        );
    }
}

fn main() {
    let args: Vec<String> = env::args().collect();
    if args.iter().any(|a| a == "--daemon") {
        let mut cfg = DaemonConfig::default();
        let mut i = 1;
        while i < args.len() {
            match args[i].as_str() {
                "--hz" if i + 1 < args.len() => {
                    if let Ok(v) = args[i + 1].parse::<u32>() {
                        cfg.hz = v;
                    }
                    i += 2;
                }
                "--rx-port" if i + 1 < args.len() => {
                    if let Ok(v) = args[i + 1].parse::<u16>() {
                        cfg.rx_port = v;
                    }
                    i += 2;
                }
                "--tx-port" if i + 1 < args.len() => {
                    if let Ok(v) = args[i + 1].parse::<u16>() {
                        cfg.tx_port = v;
                    }
                    i += 2;
                }
                "--mock" => {
                    cfg.mock_hardware = true;
                    i += 1;
                }
                "--real" => {
                    cfg.mock_hardware = false;
                    i += 1;
                }
                _ => i += 1,
            }
        }
        if let Err(e) = run_daemon(cfg) {
            eprintln!("[omx_rt_ctrl] Fatal error: {}", e);
            std::process::exit(1);
        }
    } else {
        run_benchmark_cli();
    }
}
