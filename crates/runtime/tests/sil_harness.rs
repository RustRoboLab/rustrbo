//! End-to-end headless SIL integration tests for **RustRbo**.

use std::path::PathBuf;

use rustrbo_config::RobotConfig;
use rustrbo_core::geometry::Vec2;
use rustrbo_core::locomotion::GaitType;
use rustrbo_core::safety::{FaultKind, SafetyState};
use rustrbo_core::units::Meters;
use rustrbo_hal::{ObstacleRect, StairProfile};
use rustrbo_runtime::{SimulationScenario, replay_mcap, run_headless_sil};

fn config_path(name: &str) -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("..")
        .join("..")
        .join("configs")
        .join(name)
}

fn temp_mcap(name: &str) -> PathBuf {
    let pid = std::process::id();
    let nanos = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map(|d| d.as_nanos())
        .unwrap_or(0);
    std::env::temp_dir().join(format!("rustrbo_sil_{name}_{pid}_{nanos}.mcap"))
}

#[tokio::test]
async fn diffdrive_obstacle_avoidance_without_collision() {
    let cfg = RobotConfig::from_file(config_path("robot_sim_diffdrive.toml"))
        .expect("load diffdrive config");
    let scenario = SimulationScenario {
        goal: Vec2::new(3.5, 0.0),
        obstacles: vec![ObstacleRect::new(1.0, -0.5, 1.5, 0.5)],
        command_gait: GaitType::Stand,
        robot_radius: Meters::new(0.25),
        ..SimulationScenario::default()
    };

    // 50 Hz × 8 s = 400 steps
    let report = run_headless_sil(&cfg, scenario, 400, None, None)
        .await
        .expect("SIL run");
    assert!(!report.collision_detected, "collision occurred: {report:?}");
    assert_eq!(report.final_safety_state, SafetyState::Autonomous);
    assert_eq!(report.active_fault, None);
    assert!(
        report.final_pose.position.x > 1.8,
        "robot did not advance past obstacle: {report:?}"
    );
}

#[tokio::test]
async fn lidar_dropout_triggers_safe_stop_and_halts_motion() {
    let cfg = RobotConfig::from_file(config_path("robot_sim_diffdrive.toml"))
        .expect("load diffdrive config");
    let scenario = SimulationScenario {
        goal: Vec2::new(5.0, 0.0),
        lidar_dropout_at_step: Some(25),
        command_gait: GaitType::Stand,
        ..SimulationScenario::default()
    };

    let report = run_headless_sil(&cfg, scenario, 100, None, None)
        .await
        .expect("SIL run");
    assert_eq!(report.final_safety_state, SafetyState::Fault);
    assert_eq!(report.active_fault, Some(FaultKind::SensorTimeout));
}

#[tokio::test]
async fn quadruped_stair_climb_remains_stable_within_tilt_limits() {
    let cfg = RobotConfig::from_file(config_path("robot_sim_quadruped.toml"))
        .expect("load quadruped config");
    let scenario = SimulationScenario {
        goal: Vec2::new(4.0, 0.0),
        stairs: Some(StairProfile {
            start_x: 0.5,
            tread_depth: 0.30,
            riser_height: 0.16,
            num_steps: 4,
        }),
        command_gait: GaitType::StairClimb,
        ..SimulationScenario::default()
    };

    // 100 Hz × 1.5 s = 150 steps
    let report = run_headless_sil(&cfg, scenario, 150, None, None)
        .await
        .expect("quadruped SIL run");
    assert_eq!(report.final_safety_state, SafetyState::Autonomous);
    assert_eq!(report.active_fault, None);
    assert!(
        report.max_abs_pitch_rad <= cfg.limits.max_tilt_pitch.as_f64(),
        "pitch exceeded safety bound: {report:?}"
    );
    assert!(report.final_pose.position.z.is_finite() && report.final_pose.position.z > 0.2);
}

#[tokio::test]
async fn mcap_record_and_replay_regression_captures_edge_cases() {
    let cfg = RobotConfig::from_file(config_path("robot_sim_diffdrive.toml"))
        .expect("load diffdrive config");
    let mcap_path = temp_mcap("regression");

    let scenario = SimulationScenario {
        goal: Vec2::new(4.0, 0.0),
        lidar_dropout_at_step: Some(15),
        command_gait: GaitType::Stand,
        ..SimulationScenario::default()
    };

    let report = run_headless_sil(&cfg, scenario, 60, Some(&mcap_path), None)
        .await
        .expect("SIL run with recording");
    assert!(report.records_written > 0);
    assert!(
        report.edge_cases_tagged > 0,
        "expected safety intervention edge case tags"
    );

    let replay = replay_mcap(&mcap_path).expect("replay MCAP");
    assert_eq!(replay.total_records as u64, report.records_written);
    assert_eq!(replay.edge_case_count as u64, report.edge_cases_tagged);
    assert!(replay.safety_stops > 0);
    assert!(replay.all_poses_finite);
    assert!(replay.last_timestamp_ns > replay.first_timestamp_ns);

    let _ = std::fs::remove_file(&mcap_path);
}
