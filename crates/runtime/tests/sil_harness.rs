//! End-to-end headless SIL integration tests for **RustRbo**.

use std::path::PathBuf;

use rustrbo_config::RobotConfig;
use rustrbo_core::geometry::Vec2;
use rustrbo_core::locomotion::{GaitType, LocomotionMode};
use rustrbo_core::safety::{FaultKind, SafetyState};
use rustrbo_core::units::Meters;
use rustrbo_hal::{ObstacleRect, StairProfile};
use rustrbo_runtime::{
    RunOptions, RuntimeEngine, ScenarioKind, SimulationScenario, replay_mcap, run_headless_sil,
    run_sil_with_options,
};
use rustrbo_telemetry::{TelemetrySnapshot, TelemetryState, spawn_server};
use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio::net::TcpStream;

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

fn temp_csv(name: &str) -> PathBuf {
    let pid = std::process::id();
    let nanos = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map(|d| d.as_nanos())
        .unwrap_or(0);
    std::env::temp_dir().join(format!("rustrbo_sil_{name}_{pid}_{nanos}.csv"))
}

async fn http_req(addr: std::net::SocketAddr, method: &str, path: &str, body: &str) -> u16 {
    let mut stream = TcpStream::connect(addr).await.expect("connect");
    let req = format!(
        "{method} {path} HTTP/1.1\r\nHost: {addr}\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{body}",
        body.len()
    );
    stream.write_all(req.as_bytes()).await.expect("write");
    let mut resp = String::new();
    stream.read_to_string(&mut resp).await.expect("read");
    resp.lines()
        .next()
        .expect("status line")
        .split_whitespace()
        .nth(1)
        .expect("status code")
        .parse()
        .expect("u16")
}

#[tokio::test]
async fn live_lidar_mapping_converges_free_and_occupied_cells() {
    let cfg = RobotConfig::from_file(config_path("robot_sim_diffdrive.toml"))
        .expect("load diffdrive config");
    let csv_path = temp_csv("corridor");
    let scenario = SimulationScenario::from_preset(ScenarioKind::Corridor, LocomotionMode::Wheeled);

    let report = run_sil_with_options(
        &cfg,
        scenario,
        400,
        RunOptions {
            export_csv_path: Some(&csv_path),
            ..RunOptions::default()
        },
    )
    .await
    .expect("corridor SIL run");

    assert!(!report.collision_detected, "collision occurred: {report:?}");
    assert_eq!(report.final_safety_state, SafetyState::Autonomous);
    assert!(
        report.mapped_free_cells > 10,
        "expected free cells mapped: {report:?}"
    );
    assert!(
        report.mapped_occupied_cells > 5,
        "expected occupied cells mapped: {report:?}"
    );

    let csv_text = std::fs::read_to_string(&csv_path).expect("read CSV");
    let lines: Vec<&str> = csv_text.lines().collect();
    assert_eq!(lines.len(), 401, "expected header + 400 rows");
    assert!(lines[0].starts_with("step,timestamp_ns,x_m,"));
    let _ = std::fs::remove_file(&csv_path);
}

#[tokio::test]
async fn dynamic_obstacle_avoidance_without_collision() {
    let cfg = RobotConfig::from_file(config_path("robot_sim_diffdrive.toml"))
        .expect("load diffdrive config");
    let scenario =
        SimulationScenario::from_preset(ScenarioKind::DynamicObstacle, LocomotionMode::Wheeled);

    // 50 Hz × 9 s = 450 steps
    let report = run_headless_sil(&cfg, scenario, 450, None, None)
        .await
        .expect("dynamic obstacle SIL run");
    assert!(!report.collision_detected, "collision occurred: {report:?}");
    assert_eq!(report.final_safety_state, SafetyState::Autonomous);
    assert_eq!(report.active_fault, None);
    assert!(
        report.final_pose.position.x > 2.0,
        "robot did not clear dynamic obstacle: {report:?}"
    );
    assert!(
        report.min_clearance_m > 0.20,
        "clearance too tight: {report:?}"
    );
}

#[tokio::test]
async fn operator_estop_via_telemetry_api_halts_robot() {
    let cfg = RobotConfig::from_file(config_path("robot_sim_diffdrive.toml"))
        .expect("load diffdrive config");
    let initial = TelemetrySnapshot::initial(cfg.robot.name.clone(), cfg.robot.mode);
    let (publisher, cmd_rx, state) = TelemetryState::with_commands(initial, 16);
    let server = spawn_server("127.0.0.1:0", state)
        .await
        .expect("spawn telemetry server");
    let addr = server.local_addr();

    let scenario = SimulationScenario::from_preset(ScenarioKind::Corridor, LocomotionMode::Wheeled);
    let mut engine = RuntimeEngine::new(cfg, scenario, None, None, Some(publisher))
        .expect("create runtime engine");
    engine.set_operator_receiver(cmd_rx);

    for step in 0..20 {
        let _ = engine.step_once(step).expect("step before estop");
    }
    let x_at_estop = engine.hardware().ground_pose().position.x;
    assert!(
        x_at_estop > 0.05,
        "robot should have moved before estop: {x_at_estop}"
    );

    let status = http_req(addr, "POST", "/api/estop", "{}").await;
    assert_eq!(status, 202);
    tokio::task::yield_now().await;

    for step in 20..40 {
        let _ = engine.step_once(step).expect("step after estop");
    }
    let x_after_estop = engine.hardware().ground_pose().position.x;

    assert_eq!(engine.safety().state(), SafetyState::EmergencyStop);
    assert!(engine.operator_commands_processed() >= 1);
    assert!(
        x_after_estop - x_at_estop < 0.05,
        "robot kept moving after estop: before={x_at_estop}, after={x_after_estop}"
    );
    let health_status = http_req(addr, "GET", "/health", "").await;
    assert_eq!(health_status, 503);

    server.shutdown().await.expect("shutdown server");
}

#[tokio::test]
async fn imu_stabilized_quadruped_stair_climb() {
    let cfg = RobotConfig::from_file(config_path("robot_sim_quadruped.toml"))
        .expect("load quadruped config");
    let scenario = SimulationScenario::from_preset(ScenarioKind::Stairs, LocomotionMode::Quadruped);

    // 100 Hz × 4 s = 400 steps
    let report = run_headless_sil(&cfg, scenario, 400, None, None)
        .await
        .expect("quadruped stairs SIL run");
    assert_eq!(report.final_safety_state, SafetyState::Autonomous);
    assert_eq!(report.active_fault, None);
    assert!(
        report.final_pose.position.x > 1.2,
        "quadruped did not climb forward: {report:?}"
    );
    assert!(
        report.final_pose.position.z > 0.60,
        "quadruped did not gain elevation: {report:?}"
    );
    assert!(
        report.balance_adjustments_applied > 0,
        "expected balance controller adjustments: {report:?}"
    );
    assert!(
        report.max_abs_pitch_rad <= cfg.limits.max_tilt_pitch.as_f64(),
        "pitch exceeded safety bound: {report:?}"
    );
}
