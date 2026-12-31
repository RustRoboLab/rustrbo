//! Single-binary runtime entrypoint for **RustRbo**.

#![cfg_attr(
    not(test),
    deny(clippy::unwrap_used, clippy::expect_used, clippy::panic)
)]

use std::process::ExitCode;

use rustrbo_config::RobotConfig;
use rustrbo_core::geometry::Vec2;
use rustrbo_core::locomotion::{GaitType, LocomotionMode};
use rustrbo_hal::ObstacleRect;
use rustrbo_runtime::cli::HELP_TEXT;
use rustrbo_runtime::{SimulationScenario, parse_args, replay_mcap, run_headless_sil};
use rustrbo_telemetry::{TelemetrySnapshot, TelemetryState, spawn_server};

#[tokio::main]
async fn main() -> ExitCode {
    let args = match parse_args(std::env::args().skip(1)) {
        Ok(a) => a,
        Err(e) => {
            eprintln!("error: {e}\n\n{HELP_TEXT}");
            return ExitCode::FAILURE;
        }
    };

    if args.help {
        print!("{HELP_TEXT}");
        return ExitCode::SUCCESS;
    }

    if let Some(replay_path) = &args.replay_path {
        return match replay_mcap(replay_path) {
            Ok(summary) => {
                println!(
                    "RustRbo MCAP replay OK: records={}, channels={}, edge_cases={}, safety_stops={}, all_poses_finite={}",
                    summary.total_records,
                    summary.channels,
                    summary.edge_case_count,
                    summary.safety_stops,
                    summary.all_poses_finite
                );
                if summary.all_poses_finite {
                    ExitCode::SUCCESS
                } else {
                    ExitCode::FAILURE
                }
            }
            Err(e) => {
                eprintln!("replay failed: {e}");
                ExitCode::FAILURE
            }
        };
    }

    let config = match RobotConfig::from_file(&args.config_path) {
        Ok(c) => c,
        Err(e) => {
            eprintln!(
                "failed to load config '{}': {e}",
                args.config_path.display()
            );
            return ExitCode::FAILURE;
        }
    };

    let (publisher, server) = if args.serve_telemetry {
        let initial = TelemetrySnapshot::initial(config.robot.name.clone(), config.robot.mode);
        let (pub_handle, state) = TelemetryState::channel(initial);
        match spawn_server(&config.hardware.telemetry_bind, state).await {
            Ok(srv) => {
                println!("Telemetry dashboard live at http://{}", srv.local_addr());
                (Some(pub_handle), Some(srv))
            }
            Err(e) => {
                eprintln!("failed to start telemetry server: {e}");
                return ExitCode::FAILURE;
            }
        }
    } else {
        (None, None)
    };

    let scenario = SimulationScenario {
        goal: Vec2::new(3.5, 0.0),
        obstacles: vec![ObstacleRect::new(1.0, -0.5, 1.5, 0.5)],
        command_gait: match config.robot.mode {
            LocomotionMode::Wheeled => GaitType::Stand,
            LocomotionMode::Quadruped => GaitType::Trot,
        },
        ..SimulationScenario::default()
    };

    let res = run_headless_sil(
        &config,
        scenario,
        args.sim_steps,
        args.record_path.as_deref(),
        publisher,
    )
    .await;

    if let Some(srv) = server {
        let _ = srv.shutdown().await;
    }

    match res {
        Ok(report) => {
            println!(
                "RustRbo v{} finished: robot={} mode={:?} steps={} state={:?} fault={:?} pose=({:.2}, {:.2}, {:.2}) min_clearance={:.2}m collision={} records={} edge_cases={}",
                env!("CARGO_PKG_VERSION"),
                report.robot_name,
                report.mode,
                report.steps_executed,
                report.final_safety_state,
                report.active_fault,
                report.final_pose.position.x,
                report.final_pose.position.y,
                report.final_pose.position.z,
                report.min_clearance_m,
                report.collision_detected,
                report.records_written,
                report.edge_cases_tagged
            );
            if report.collision_detected {
                ExitCode::FAILURE
            } else {
                ExitCode::SUCCESS
            }
        }
        Err(e) => {
            eprintln!("runtime error: {e}");
            ExitCode::FAILURE
        }
    }
}
