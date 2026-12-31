//! Deterministic System 0 loop integrated with System 1/2 planning, perception,
//! blackbox MCAP recording, and telemetry streaming.

use std::fmt::Write as _;
use std::path::Path;
use std::sync::Arc;

use rustrbo_blackbox::{
    BlackboxError, BlackboxHandle, BlackboxRecord, BlackboxRecorder, BlackboxReplayer,
    EdgeCasePolicy, RecorderConfig,
};
use rustrbo_config::{ConfigError, RobotConfig};
use rustrbo_control::{
    BalanceGains, BodyBalanceController, ContactAdaptationConfig, DiffDriveController,
    DiffDriveParams, PidParams, QuadrupedController, QuadrupedGeometry, StairContactAdapter,
    TrotGaitParams,
};
use rustrbo_core::geometry::{Pose3D, Twist, Vec2};
use rustrbo_core::locomotion::{GaitType, LegId, LocomotionCommand, LocomotionMode};
use rustrbo_core::safety::{FaultKind, HealthStatus, SafetyState};
use rustrbo_core::sensors::{BoundingBox2D, Detection, DetectionClass};
use rustrbo_core::traits::{
    Actuator, CoreError, LocomotionController, SafetyCheck, StateEstimator,
};
use rustrbo_core::units::{
    Meters, MetersPerSecond, MetersPerSecondSq, Radians, RadiansPerSecond, Seconds, TimestampNs,
};
use rustrbo_estimation::{
    EkfConfig, LegKinematicsParams, LeggedOdometryIntegrator, PlanarEkf, WheelOdometryIntegrator,
};
use rustrbo_hal::{
    DynamicObstacle, MockHardware, MockHardwareConfig, ObstacleRect, SensorNoiseConfig,
    StairProfile,
};
use rustrbo_perception_ai::{
    ImageFrame, MockInferenceEngine, PerceptionConfig, PerceptionHandle, PerceptionMode,
    PerceptionWorker,
};
use rustrbo_planning::{
    AStarPlanner, CellState, DwaConfig, DwaPlanner, GridCoord, MapperConfig, MissionContext,
    OccupancyGrid, OccupancyMapper, Selector, behavior_tree::BehaviorNode,
    behavior_tree::build_default_mission_tree,
};
use rustrbo_safety::{SafetyError, SafetyEvent, SafetySupervisor, SafetyThresholds};
use rustrbo_telemetry::{
    OperatorCommand, OperatorCommandReceiver, OperatorMode, TelemetryError, TelemetryPublisher,
    TelemetrySnapshot,
};
use serde::{Deserialize, Serialize};
use thiserror::Error;

use crate::cli::ScenarioKind;

/// Unified runtime error enum.
#[derive(Debug, Error)]
pub enum RuntimeError {
    #[error("configuration error: {0}")]
    Config(#[from] ConfigError),
    #[error("core error: {0}")]
    Core(#[from] CoreError),
    #[error("safety error: {0}")]
    Safety(String),
    #[error("blackbox error: {0}")]
    Blackbox(#[from] BlackboxError),
    #[error("telemetry error: {0}")]
    Telemetry(#[from] TelemetryError),
    #[error("I/O error: {0}")]
    Io(#[from] std::io::Error),
    #[error("CLI argument error: {0}")]
    Cli(String),
}

impl From<SafetyError> for RuntimeError {
    fn from(value: SafetyError) -> Self {
        Self::Safety(format!("{value:?}"))
    }
}

/// Headless SIL simulation scenario definition.
#[derive(Clone, Debug)]
pub struct SimulationScenario {
    pub goal: Vec2,
    pub obstacles: Vec<ObstacleRect>,
    pub dynamic_obstacles: Vec<DynamicObstacle>,
    pub stairs: Option<StairProfile>,
    pub lidar_dropout_at_step: Option<u64>,
    pub command_gait: GaitType,
    pub robot_radius: Meters,
    pub noise: SensorNoiseConfig,
    pub enable_live_mapping: bool,
    pub enable_quadruped_balance: bool,
}

impl Default for SimulationScenario {
    fn default() -> Self {
        Self {
            goal: Vec2::new(3.5, 0.0),
            obstacles: Vec::new(),
            dynamic_obstacles: Vec::new(),
            stairs: None,
            lidar_dropout_at_step: None,
            command_gait: GaitType::Trot,
            robot_radius: Meters::new(0.25),
            noise: SensorNoiseConfig::default(),
            enable_live_mapping: false,
            enable_quadruped_balance: false,
        }
    }
}

impl SimulationScenario {
    /// Builds one of the canonical CLI SIL preset scenarios.
    pub fn from_preset(kind: ScenarioKind, mode: LocomotionMode) -> Self {
        let default_gait = match mode {
            LocomotionMode::Wheeled => GaitType::Stand,
            LocomotionMode::Quadruped => GaitType::Trot,
        };
        match kind {
            ScenarioKind::Corridor => Self {
                goal: Vec2::new(3.6, 0.0),
                obstacles: vec![
                    ObstacleRect::new(-1.0, -1.9, 5.0, -1.5),
                    ObstacleRect::new(-1.0, 1.5, 5.0, 1.9),
                    ObstacleRect::new(1.1, -0.45, 1.6, 0.45),
                ],
                command_gait: default_gait,
                enable_live_mapping: true,
                ..Self::default()
            },
            ScenarioKind::Stairs => Self {
                goal: Vec2::new(3.0, 0.0),
                stairs: Some(StairProfile {
                    start_x: 0.4,
                    tread_depth: 0.30,
                    riser_height: 0.16,
                    num_steps: 4,
                }),
                command_gait: GaitType::StairClimb,
                enable_quadruped_balance: true,
                noise: SensorNoiseConfig {
                    imu_angle_sigma: Radians::new(0.01),
                    imu_gyro_sigma: RadiansPerSecond::new(0.02),
                    ..SensorNoiseConfig::default()
                },
                ..Self::default()
            },
            ScenarioKind::DynamicObstacle => Self {
                goal: Vec2::new(3.8, 0.0),
                obstacles: vec![
                    ObstacleRect::new(-1.0, -2.2, 5.0, -1.8),
                    ObstacleRect::new(-1.0, 1.8, 5.0, 2.2),
                ],
                dynamic_obstacles: vec![DynamicObstacle::new(
                    ObstacleRect::new(1.6, -0.1, 2.0, 0.3),
                    MetersPerSecond::new(0.0),
                    MetersPerSecond::new(0.35),
                    ObstacleRect::new(1.5, -0.2, 2.1, 1.4),
                )],
                noise: SensorNoiseConfig {
                    lidar_range_sigma: Meters::new(0.01),
                    imu_angle_sigma: Radians::new(0.005),
                    wheel_vel_sigma: MetersPerSecond::new(0.01),
                    ..SensorNoiseConfig::default()
                },
                command_gait: default_gait,
                enable_live_mapping: true,
                ..Self::default()
            },
            ScenarioKind::LidarDropout => Self {
                goal: Vec2::new(4.0, 0.0),
                lidar_dropout_at_step: Some(25),
                command_gait: default_gait,
                ..Self::default()
            },
        }
    }
}

/// Per-tick telemetry row exported to CSV via `--export-csv`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct TelemetryCsvRow {
    pub step: u64,
    pub timestamp_ns: u64,
    pub x_m: f64,
    pub y_m: f64,
    pub z_m: f64,
    pub yaw_rad: f64,
    pub pitch_rad: f64,
    pub linear_x_mps: f64,
    pub angular_z_radps: f64,
    pub safety_state: SafetyState,
    pub min_clearance_m: f64,
    pub mapped_occupied_cells: usize,
}

/// Writes per-tick simulation telemetry rows to a CSV file.
pub fn export_csv(path: &Path, rows: &[TelemetryCsvRow]) -> Result<(), RuntimeError> {
    let mut out = String::with_capacity(rows.len().saturating_mul(96).saturating_add(160));
    out.push_str(
        "step,timestamp_ns,x_m,y_m,z_m,yaw_rad,pitch_rad,linear_x_mps,angular_z_radps,safety_state,min_clearance_m,mapped_occupied_cells\n",
    );
    for row in rows {
        let _ = writeln!(
            out,
            "{},{},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:?},{:.6},{}",
            row.step,
            row.timestamp_ns,
            row.x_m,
            row.y_m,
            row.z_m,
            row.yaw_rad,
            row.pitch_rad,
            row.linear_x_mps,
            row.angular_z_radps,
            row.safety_state,
            row.min_clearance_m,
            row.mapped_occupied_cells
        );
    }
    std::fs::write(path, out)?;
    Ok(())
}

/// Optional I/O handles passed to [`run_sil_with_options`].
#[derive(Default)]
pub struct RunOptions<'a> {
    pub record_path: Option<&'a Path>,
    pub export_csv_path: Option<&'a Path>,
    pub telemetry: Option<TelemetryPublisher>,
    pub operator_rx: Option<OperatorCommandReceiver>,
}

/// Metrics returned at the end of a headless SIL run.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SimulationReport {
    pub robot_name: String,
    pub mode: LocomotionMode,
    pub steps_executed: u64,
    pub final_pose: Pose3D,
    pub final_safety_state: SafetyState,
    pub active_fault: Option<FaultKind>,
    pub min_clearance_m: f64,
    pub collision_detected: bool,
    pub max_abs_pitch_rad: f64,
    pub records_written: u64,
    pub edge_cases_tagged: u64,
    pub mapped_occupied_cells: usize,
    pub mapped_free_cells: usize,
    pub operator_commands_processed: u64,
    pub balance_adjustments_applied: u64,
}

/// Summary produced when replaying an MCAP blackbox log.
#[derive(Clone, Debug, Eq, PartialEq, Serialize, Deserialize)]
pub struct ReplaySummary {
    pub total_records: usize,
    pub edge_case_count: usize,
    pub channels: usize,
    pub safety_stops: usize,
    pub first_timestamp_ns: u64,
    pub last_timestamp_ns: u64,
    pub all_poses_finite: bool,
}

enum RobotController {
    DiffDrive(DiffDriveController),
    Quadruped(QuadrupedController),
}

impl RobotController {
    fn compute(
        &mut self,
        cmd: &LocomotionCommand,
        dt: Seconds,
    ) -> Result<rustrbo_core::locomotion::ActuatorOutput, CoreError> {
        match self {
            Self::DiffDrive(c) => c.compute(cmd, dt),
            Self::Quadruped(c) => c.compute(cmd, dt),
        }
    }
}

enum RobotOdometry {
    Wheeled(WheelOdometryIntegrator),
    Quadruped(LeggedOdometryIntegrator),
}

/// Integrated System 0 + System 1/2 runtime engine.
pub struct RuntimeEngine {
    config: RobotConfig,
    dt: Seconds,
    dt_ms: u64,
    scenario: SimulationScenario,
    hardware: MockHardware,
    safety: SafetySupervisor,
    controller: RobotController,
    odometry: RobotOdometry,
    ekf: PlanarEkf,
    grid: OccupancyGrid,
    mapper: OccupancyMapper,
    global_path: Vec<Vec2>,
    wp_idx: usize,
    dwa: DwaPlanner,
    balance: BodyBalanceController,
    contact_adapter: StairContactAdapter,
    quad_geom: QuadrupedGeometry,
    mission_tree: Selector<MissionContext>,
    mission_ctx: MissionContext,
    blackbox: Option<BlackboxHandle>,
    perception: Option<PerceptionHandle>,
    telemetry: Option<TelemetryPublisher>,
    operator_rx: Option<OperatorCommandReceiver>,
    teleop_twist: Twist,
    operator_commands_processed: u64,
    balance_adjustments_applied: u64,
    csv_rows: Vec<TelemetryCsvRow>,
    collect_csv: bool,
    current_twist: Twist,
    last_planned_twist: Twist,
    min_clearance_m: f64,
    collision_detected: bool,
    max_abs_pitch_rad: f64,
    ticks: u64,
}

impl RuntimeEngine {
    /// Constructs a validated runtime engine and transitions safety from `Init` -> `Autonomous`.
    pub fn new(
        config: RobotConfig,
        scenario: SimulationScenario,
        blackbox: Option<BlackboxHandle>,
        perception: Option<PerceptionHandle>,
        telemetry: Option<TelemetryPublisher>,
    ) -> Result<Self, RuntimeError> {
        config.validate()?;
        let dt_s = 1.0 / (config.robot.control_hz as f64);
        let dt = Seconds::new(dt_s);
        let dt_ms = (1000 / u64::from(config.robot.control_hz)).max(1);

        let track_width = config
            .diff_drive
            .map(|d| d.track_width)
            .unwrap_or(Meters::new(0.30));
        let nominal_height = config
            .quadruped
            .map(|q| q.nominal_body_height)
            .unwrap_or(Meters::new(0.28));

        let mut hardware = MockHardware::new(MockHardwareConfig {
            mode: config.robot.mode,
            track_width,
            nominal_body_height: nominal_height,
            lidar_rays: 72,
            ..MockHardwareConfig::default()
        });
        for obs in &scenario.obstacles {
            let _ = hardware.add_obstacle(*obs);
        }
        for dyn_obs in &scenario.dynamic_obstacles {
            let _ = hardware.add_dynamic_obstacle(*dyn_obs);
        }
        hardware.set_noise(scenario.noise);
        if let Some(stairs) = scenario.stairs {
            hardware.set_stairs(stairs);
        }

        let thresholds = SafetyThresholds {
            imu_timeout_ms: config.safety.imu_timeout_ms,
            lidar_timeout_ms: config.safety.lidar_timeout_ms,
            odometry_timeout_ms: config.safety.odometry_timeout_ms,
            heartbeat_timeout_ms: config.safety.heartbeat_timeout_ms,
            require_lidar: config.safety.require_lidar,
            max_tilt_roll: config.limits.max_tilt_roll,
            max_tilt_pitch: config.limits.max_tilt_pitch,
            min_battery_voltage: config.safety.min_battery_voltage,
            max_battery_current: config.safety.max_battery_current,
            max_linear_vel: config.limits.max_linear_vel,
            max_lateral_vel: config.limits.max_lateral_vel,
            max_angular_vel: config.limits.max_angular_vel,
            min_collision_distance: config.limits.min_collision_distance,
        };
        let mut safety = SafetySupervisor::new(thresholds);

        let quad_geom = config
            .quadruped
            .map(|q| QuadrupedGeometry {
                hip_length: q.hip_length,
                thigh_length: q.thigh_length,
                calf_length: q.calf_length,
                body_length: q.body_length,
                body_width: q.body_width,
                nominal_body_height: q.nominal_body_height,
                min_body_height: q.min_body_height,
                max_body_height: q.max_body_height,
                max_step_height: q.max_step_height,
                max_joint_torque: q.max_joint_torque,
                max_joint_vel: q.max_joint_vel,
                default_kp: q.default_kp,
                default_kd: q.default_kd,
                mass_kg: config.robot.mass_kg,
            })
            .unwrap_or_default();

        let controller = match config.robot.mode {
            LocomotionMode::Wheeled => {
                let dd = config
                    .diff_drive
                    .ok_or_else(|| RuntimeError::Cli("missing diff_drive config".to_string()))?;
                RobotController::DiffDrive(DiffDriveController::new(DiffDriveParams {
                    wheel_radius: dd.wheel_radius,
                    track_width: dd.track_width,
                    max_wheel_vel: dd.max_wheel_vel,
                    max_wheel_accel: config.limits.max_linear_accel,
                    pid: PidParams::new(
                        dd.pid.kp,
                        dd.pid.ki,
                        dd.pid.kd,
                        dd.pid.integral_limit,
                        dd.max_wheel_vel.as_f64(),
                    ),
                }))
            }
            LocomotionMode::Quadruped => RobotController::Quadruped(QuadrupedController::new(
                quad_geom,
                TrotGaitParams::default(),
            )),
        };

        let odometry = match config.robot.mode {
            LocomotionMode::Wheeled => {
                RobotOdometry::Wheeled(WheelOdometryIntegrator::new(track_width))
            }
            LocomotionMode::Quadruped => {
                let q = config
                    .quadruped
                    .unwrap_or_else(|| rustrbo_config::QuadrupedConfig {
                        hip_length: Meters::new(0.08),
                        thigh_length: Meters::new(0.21),
                        calf_length: Meters::new(0.21),
                        body_length: Meters::new(0.42),
                        body_width: Meters::new(0.22),
                        nominal_body_height: Meters::new(0.28),
                        min_body_height: Meters::new(0.16),
                        max_body_height: Meters::new(0.36),
                        max_step_height: Meters::new(0.19),
                        max_joint_torque: rustrbo_core::units::NewtonMeters::new(24.0),
                        max_joint_vel: RadiansPerSecond::new(18.0),
                        default_kp: 35.0,
                        default_kd: 1.2,
                    });
                RobotOdometry::Quadruped(LeggedOdometryIntegrator::new(LegKinematicsParams {
                    hip_length: q.hip_length,
                    thigh_length: q.thigh_length,
                    calf_length: q.calf_length,
                    body_length: q.body_length,
                    body_width: q.body_width,
                }))
            }
        };

        // Build planning grid mirroring scenario obstacles.
        let mut grid = OccupancyGrid::new(24, 24, Meters::new(0.5), Vec2::new(-6.0, -6.0));
        for obs in &scenario.obstacles {
            for gy in 0..grid.height() {
                for gx in 0..grid.width() {
                    let coord = GridCoord::new(gx, gy);
                    if let Some(c) = grid.grid_to_world(coord)
                        && c.x + 0.25 > obs.x_min
                        && c.x - 0.25 < obs.x_max
                        && c.y + 0.25 > obs.y_min
                        && c.y - 0.25 < obs.y_max
                    {
                        let _ = grid.set_cell(coord, CellState::Occupied);
                    }
                }
            }
        }

        let inflated = grid.inflated(scenario.robot_radius);
        let global_path = AStarPlanner::new()
            .plan(&inflated, Vec2::new(0.0, 0.0), scenario.goal, None)
            .unwrap_or_else(|_| vec![scenario.goal]);

        let dwa = DwaPlanner::new(DwaConfig {
            max_linear_vel: config.limits.max_linear_vel,
            min_linear_vel: MetersPerSecond::new(0.0),
            max_angular_vel: config.limits.max_angular_vel,
            max_linear_accel: config.limits.max_linear_accel.as_f64(),
            robot_radius: scenario.robot_radius,
            predict_time: Seconds::new(1.2),
            ..DwaConfig::default()
        });

        // Prime initial healthy sensor snapshot so FSM enters Autonomous cleanly.
        let t0 = TimestampNs::ZERO;
        hardware.step(dt, t0);
        safety.transition(SafetyEvent::InitializeComplete, t0)?;
        safety.feed_imu(&hardware.read_imu());
        if let Ok(scan) = hardware.read_lidar() {
            safety.feed_lidar(&scan);
        }
        safety.feed_odometry(t0);
        safety.feed_heartbeat(t0);
        safety.feed_battery(&hardware.read_battery());
        safety.transition(SafetyEvent::RequestAutonomous, t0)?;

        Ok(Self {
            config,
            dt,
            dt_ms,
            scenario,
            hardware,
            safety,
            controller,
            odometry,
            ekf: PlanarEkf::new(EkfConfig::default()),
            grid,
            mapper: OccupancyMapper::new(
                48,
                48,
                Meters::new(0.25),
                Vec2::new(-6.0, -6.0),
                MapperConfig::default(),
            ),
            global_path,
            wp_idx: 0,
            dwa,
            balance: BodyBalanceController::new(BalanceGains::default()),
            contact_adapter: StairContactAdapter::new(ContactAdaptationConfig::default()),
            quad_geom,
            mission_tree: build_default_mission_tree(),
            mission_ctx: MissionContext {
                has_goal: true,
                battery_ok: true,
                stairs_ahead: false,
                ..MissionContext::default()
            },
            blackbox,
            perception,
            telemetry,
            operator_rx: None,
            teleop_twist: Twist::ZERO,
            operator_commands_processed: 0,
            balance_adjustments_applied: 0,
            csv_rows: Vec::new(),
            collect_csv: false,
            current_twist: Twist::ZERO,
            last_planned_twist: Twist::ZERO,
            min_clearance_m: f64::INFINITY,
            collision_detected: false,
            max_abs_pitch_rad: 0.0,
            ticks: 0,
        })
    }

    /// Attaches a bounded operator command receiver polled on every System 0 tick.
    pub fn set_operator_receiver(&mut self, rx: OperatorCommandReceiver) {
        self.operator_rx = Some(rx);
    }

    /// Enables collecting per-tick [`TelemetryCsvRow`] entries for later CSV export.
    pub fn enable_csv_collection(&mut self) {
        self.collect_csv = true;
    }

    #[inline]
    pub fn csv_rows(&self) -> &[TelemetryCsvRow] {
        &self.csv_rows
    }

    #[inline]
    pub const fn operator_commands_processed(&self) -> u64 {
        self.operator_commands_processed
    }

    #[inline]
    pub const fn balance_adjustments_applied(&self) -> u64 {
        self.balance_adjustments_applied
    }

    /// Returns `(free_cells, occupied_cells)` observed by the live `OccupancyMapper`.
    pub fn mapped_cell_counts(&self) -> (usize, usize) {
        let map = self.mapper.grid();
        let mut free = 0usize;
        let mut occupied = 0usize;
        for gy in 0..map.height() {
            for gx in 0..map.width() {
                match map.cell(GridCoord::new(gx, gy)) {
                    Some(CellState::Free) => free = free.saturating_add(1),
                    Some(CellState::Occupied) => occupied = occupied.saturating_add(1),
                    _ => {}
                }
            }
        }
        (free, occupied)
    }

    /// Executes a single deterministic System 0 tick.
    pub fn step_once(&mut self, step_idx: u64) -> Result<HealthStatus, RuntimeError> {
        let now = TimestampNs::from_millis((step_idx + 1).saturating_mul(self.dt_ms));
        self.ticks = self.ticks.saturating_add(1);

        // Drain queued operator commands without blocking System 0.
        if let Some(rx) = &mut self.operator_rx {
            while let Some(op_cmd) = rx.try_recv() {
                self.operator_commands_processed =
                    self.operator_commands_processed.saturating_add(1);
                match op_cmd {
                    OperatorCommand::EmergencyStop => {
                        let _ = self
                            .safety
                            .transition(SafetyEvent::TriggerEmergencyStop, now);
                        let _ = self.hardware.emergency_stop();
                    }
                    OperatorCommand::ResetSafety => {
                        let cleared = match self.safety.state() {
                            SafetyState::EmergencyStop => self
                                .safety
                                .transition(SafetyEvent::ResetEmergencyStop, now)
                                .is_ok(),
                            SafetyState::Fault => {
                                self.safety.transition(SafetyEvent::ClearFault, now).is_ok()
                            }
                            _ => false,
                        };
                        if cleared {
                            self.hardware.clear_emergency_stop();
                        }
                    }
                    OperatorCommand::SetMode(mode) => {
                        let event = match mode {
                            OperatorMode::Idle => SafetyEvent::RequestIdle,
                            OperatorMode::Autonomous => SafetyEvent::RequestAutonomous,
                            OperatorMode::ManualOverride => SafetyEvent::RequestManualOverride,
                        };
                        let _ = self.safety.transition(event, now);
                    }
                    OperatorCommand::Teleop(twist) => {
                        self.teleop_twist = twist;
                    }
                }
            }
        }

        if self.scenario.lidar_dropout_at_step == Some(step_idx) {
            self.hardware.set_lidar_enabled(false);
        }

        // Submit periodic mock camera frame to System 1 perception worker (non-blocking).
        if let Some(perc) = &self.perception
            && step_idx.is_multiple_of(5)
        {
            let _ = perc.submit_frame(ImageFrame::new(step_idx, now, 32, 32, Arc::from([0u8; 64])));
        }

        let imu = self.hardware.read_imu();
        let battery = self.hardware.read_battery();
        self.safety.feed_imu(&imu);
        self.safety.feed_battery(&battery);
        self.safety.feed_heartbeat(now);

        let ground_pose = self.hardware.ground_pose();
        let lidar_scan = self.hardware.read_lidar().ok();
        let min_obstacle = if let Some(scan) = &lidar_scan {
            self.safety.feed_lidar(scan);
            self.mapper.update_scan(ground_pose.to_pose2d(), scan);
            scan.min_valid_range()
        } else {
            None
        };

        // Odometry + EKF fusion.
        let odom_twist = match &mut self.odometry {
            RobotOdometry::Wheeled(w) => {
                let sample = self.hardware.read_wheel_odometry();
                let (_, tw) = w.update(&sample)?;
                self.safety.feed_odometry(sample.timestamp);
                tw
            }
            RobotOdometry::Quadruped(q) => {
                let sample = self.hardware.read_quadruped_state();
                let (pose3, tw) = q.update(&sample, Some(imu.orientation.yaw))?;
                self.ekf.set_height(Meters::new(pose3.position.z));
                self.safety.feed_odometry(sample.timestamp);
                tw
            }
        };
        self.ekf.update_odometry_twist(odom_twist, self.dt);
        self.ekf.update_imu(&imu);
        self.current_twist = self.ekf.twist();

        // Evaluate safety invariants.
        let health = self.safety.evaluate(now);
        let pos = Vec2::new(ground_pose.position.x, ground_pose.position.y);
        let grid_clearance = self
            .grid
            .nearest_obstacle_distance(pos, Meters::new(5.0))
            .as_f64();
        let hw_clearance = self.hardware.min_obstacle_clearance(pos).as_f64();
        let clearance = grid_clearance.min(hw_clearance);
        if clearance < self.min_clearance_m {
            self.min_clearance_m = clearance;
        }
        let has_obstacles =
            !self.scenario.obstacles.is_empty() || !self.scenario.dynamic_obstacles.is_empty();
        if has_obstacles && clearance <= self.scenario.robot_radius.as_f64() * 0.5 {
            self.collision_detected = true;
        }
        let pitch_abs = ground_pose.orientation.pitch.as_f64().abs();
        if pitch_abs > self.max_abs_pitch_rad {
            self.max_abs_pitch_rad = pitch_abs;
        }

        let cmd = if health.state.is_safe_stop() {
            let _ = self.hardware.emergency_stop();
            LocomotionCommand::stop(now)
        } else {
            self.mission_ctx.battery_ok = battery.voltage >= self.config.safety.min_battery_voltage;
            self.mission_ctx.stairs_ahead = self.scenario.stairs.is_some();
            let _ = self.mission_tree.tick(&mut self.mission_ctx);

            while self.wp_idx + 1 < self.global_path.len()
                && self
                    .global_path
                    .get(self.wp_idx)
                    .map(|wp| pos.distance_to(*wp) < 0.75)
                    .unwrap_or(false)
            {
                self.wp_idx = self.wp_idx.saturating_add(1);
            }
            let target = self
                .global_path
                .get(self.wp_idx)
                .copied()
                .unwrap_or(self.scenario.goal);

            let mut planned_twist = match health.state {
                SafetyState::ManualOverride => self.teleop_twist,
                SafetyState::Idle => Twist::ZERO,
                _ if self.scenario.stairs.is_some()
                    && self.config.robot.mode == LocomotionMode::Quadruped =>
                {
                    Twist::new(
                        MetersPerSecond::new(0.45),
                        MetersPerSecond::new(0.0),
                        RadiansPerSecond::new(0.0),
                    )
                }
                _ => {
                    // Run System 1 DWA planner at 10 Hz (`control_dt = 0.1 s`) and cache between System 0 ticks.
                    let plan_stride = (self.config.robot.control_hz / 10).max(1) as u64;
                    if step_idx.is_multiple_of(plan_stride) {
                        let plan_dt = Seconds::new((plan_stride as f64) * self.dt.as_f64());
                        let live_twist = if !self.scenario.dynamic_obstacles.is_empty() {
                            let mut local_grid = self.grid.clone();
                            if let Some(scan) = &lidar_scan {
                                let yaw = ground_pose.orientation.yaw.as_f64();
                                let max_r = scan.range_max.as_f64();
                                for (i, &r_f32) in scan.ranges().iter().enumerate() {
                                    let r = f64::from(r_f32);
                                    if !r.is_finite()
                                        || r < scan.range_min.as_f64()
                                        || r >= max_r - 1e-3
                                    {
                                        continue;
                                    }
                                    if let Some(local_a) = scan.angle_at(i) {
                                        let wa = yaw + local_a.as_f64();
                                        let wx = pos.x + r * wa.cos();
                                        let wy = pos.y + r * wa.sin();
                                        if let Some(coord) =
                                            local_grid.world_to_grid(Vec2::new(wx, wy))
                                        {
                                            let _ = local_grid.set_cell(coord, CellState::Occupied);
                                        }
                                    }
                                }
                            }
                            let mut target_idx = self.wp_idx;
                            while target_idx + 1 < self.global_path.len() {
                                let Some(&wp) = self.global_path.get(target_idx) else {
                                    break;
                                };
                                let clear = local_grid
                                    .nearest_obstacle_distance(wp, Meters::new(0.75))
                                    .as_f64();
                                if clear < self.scenario.robot_radius.as_f64() + 0.25 {
                                    target_idx = target_idx.saturating_add(1);
                                } else {
                                    break;
                                }
                            }
                            let local_target = self
                                .global_path
                                .get(target_idx)
                                .copied()
                                .unwrap_or(self.scenario.goal);
                            self.dwa.compute_command(
                                ground_pose.to_pose2d(),
                                self.current_twist,
                                local_target,
                                &local_grid,
                                plan_dt,
                            )
                        } else {
                            self.dwa.compute_command(
                                ground_pose.to_pose2d(),
                                self.current_twist,
                                target,
                                &self.grid,
                                plan_dt,
                            )
                        };
                        self.last_planned_twist = live_twist;
                    }
                    self.last_planned_twist
                }
            };

            // Yield smoothly on every System 0 tick if a dynamic obstacle occupies the forward path box.
            if health.state == SafetyState::Autonomous
                && !self.scenario.dynamic_obstacles.is_empty()
                && let Some(scan) = &lidar_scan
            {
                let v = self.current_twist.linear_x.as_f64().max(0.0);
                let max_accel = self.config.limits.max_linear_accel.as_f64().max(0.1);
                let braking_dist = (v * v) / (2.0 * max_accel);
                let yield_x = self.scenario.robot_radius.as_f64() + 0.35 + braking_dist;
                let yield_y = self.scenario.robot_radius.as_f64() + 0.20;
                let path_blocked = scan.ranges().iter().enumerate().any(|(i, &r_f32)| {
                    let r = f64::from(r_f32);
                    if !r.is_finite()
                        || r < scan.range_min.as_f64()
                        || r >= scan.range_max.as_f64() - 1e-3
                    {
                        return false;
                    }
                    if let Some(a) = scan.angle_at(i) {
                        let ang = a.as_f64();
                        let rx = r * ang.cos();
                        let ry = r * ang.sin();
                        rx > 0.0 && rx < yield_x && ry.abs() < yield_y
                    } else {
                        false
                    }
                });
                if path_blocked {
                    planned_twist.linear_x = MetersPerSecond::new(0.0);
                }
            }

            let raw_cmd = LocomotionCommand {
                timestamp: now,
                twist: planned_twist,
                body_height: self.config.quadruped.map(|q| q.nominal_body_height),
                body_pitch: if self.scenario.stairs.is_some() {
                    Some(Radians::new(0.20))
                } else {
                    None
                },
                step_height: if self.scenario.stairs.is_some() {
                    Some(Meters::new(0.16))
                } else {
                    None
                },
                gait: self.scenario.command_gait,
            };
            let safe_cmd = self.safety.filter_command(&raw_cmd);
            let output = self.controller.compute(&safe_cmd, self.dt)?;
            self.hardware.apply(&output)?;

            if self.config.robot.mode == LocomotionMode::Quadruped {
                self.hardware.set_quadruped_body_twist(safe_cmd.twist);
                if self.scenario.enable_quadruped_balance {
                    let offsets = self.balance.compute_leg_height_offsets(
                        imu.orientation,
                        imu.gyro,
                        Radians::new(0.0),
                        Radians::new(0.10),
                        &self.quad_geom,
                    );
                    let q_state = self.hardware.read_quadruped_state();
                    for contact in q_state.contacts {
                        let _ = self.contact_adapter.update(
                            contact.leg,
                            false,
                            0.0,
                            contact,
                            Meters::new(0.0),
                            self.dt,
                        );
                    }
                    let fl = offsets
                        .get(LegId::FrontLeft.index())
                        .map_or(0.0, |m| m.as_f64());
                    let fr = offsets
                        .get(LegId::FrontRight.index())
                        .map_or(0.0, |m| m.as_f64());
                    let rl = offsets
                        .get(LegId::RearLeft.index())
                        .map_or(0.0, |m| m.as_f64());
                    let rr = offsets
                        .get(LegId::RearRight.index())
                        .map_or(0.0, |m| m.as_f64());
                    let diff = 0.5 * ((fl + fr) - (rl + rr));
                    let body_len = self.quad_geom.body_length.as_f64().max(0.1);
                    let bal_comp = (diff / body_len).clamp(-0.35, 0.35);
                    if offsets.iter().any(|o| o.as_f64().abs() > 1e-6) {
                        self.balance_adjustments_applied =
                            self.balance_adjustments_applied.saturating_add(1);
                    }
                    let damped_pitch = (0.5 * ground_pose.orientation.pitch.as_f64()
                        - 0.5 * bal_comp)
                        .clamp(-0.35, 0.35);
                    self.hardware
                        .set_quadruped_pitch_compensation(Radians::new(damped_pitch));
                }
            }
            safe_cmd
        };

        self.hardware.step(self.dt, now);

        if self.collect_csv {
            let (_, mapped_occ) = self.mapped_cell_counts();
            self.csv_rows.push(TelemetryCsvRow {
                step: step_idx,
                timestamp_ns: now.as_u64(),
                x_m: ground_pose.position.x,
                y_m: ground_pose.position.y,
                z_m: ground_pose.position.z,
                yaw_rad: ground_pose.orientation.yaw.as_f64(),
                pitch_rad: ground_pose.orientation.pitch.as_f64(),
                linear_x_mps: self.current_twist.linear_x.as_f64(),
                angular_z_radps: self.current_twist.angular_z.as_f64(),
                safety_state: health.state,
                min_clearance_m: if clearance.is_finite() {
                    clearance
                } else {
                    -1.0
                },
                mapped_occupied_cells: mapped_occ,
            });
        }

        // Emit non-blocking blackbox records.
        if let Some(bb) = &self.blackbox {
            let _ = bb.try_record(BlackboxRecord::Imu(imu));
            let _ = bb.try_record(BlackboxRecord::Pose {
                timestamp: now,
                pose: self.ekf.pose(),
            });
            let _ = bb.try_record(BlackboxRecord::Command(cmd));
            let _ = bb.try_record(BlackboxRecord::Health(health));
            if let Some(scan) = lidar_scan
                && step_idx.is_multiple_of(5)
            {
                let _ = bb.try_record(BlackboxRecord::LaserScan(Box::new(scan)));
            }
        }

        // Publish non-blocking live telemetry snapshot.
        if let Some(tel) = &self.telemetry {
            let perception_active = self
                .perception
                .as_ref()
                .map(|p| matches!(p.effective_mode(now), PerceptionMode::AiActive))
                .unwrap_or(false);
            let lidar_xy = lidar_scan
                .as_ref()
                .map(|s| rustrbo_telemetry::downsample_lidar_xy(ground_pose, s, 72))
                .unwrap_or_default();
            let path_xy = self
                .global_path
                .iter()
                .map(|wp| [wp.x as f32, wp.y as f32])
                .collect();
            tel.publish(TelemetrySnapshot {
                robot_name: self.config.robot.name.clone(),
                mode: self.config.robot.mode,
                timestamp: now,
                health,
                pose: self.hardware.ground_pose(),
                twist: self.current_twist,
                battery: Some(battery),
                min_obstacle_distance: min_obstacle,
                perception_active,
                tick_count: self.ticks,
                lidar_xy,
                path_xy,
            });
        }

        Ok(health)
    }

    #[inline]
    pub const fn hardware(&self) -> &MockHardware {
        &self.hardware
    }

    #[inline]
    pub const fn safety(&self) -> &SafetySupervisor {
        &self.safety
    }
}

/// Runs a complete headless SIL simulation, optionally recording to MCAP.
pub async fn run_headless_sil(
    config: &RobotConfig,
    scenario: SimulationScenario,
    steps: u64,
    record_path: Option<&Path>,
    telemetry: Option<TelemetryPublisher>,
) -> Result<SimulationReport, RuntimeError> {
    run_sil_with_options(
        config,
        scenario,
        steps,
        RunOptions {
            record_path,
            telemetry,
            ..RunOptions::default()
        },
    )
    .await
}

/// Runs a headless SIL simulation with full optional recording, CSV export, telemetry,
/// and operator command integration.
pub async fn run_sil_with_options(
    config: &RobotConfig,
    scenario: SimulationScenario,
    steps: u64,
    options: RunOptions<'_>,
) -> Result<SimulationReport, RuntimeError> {
    let recorder_pair = if let Some(path) = options.record_path {
        let (handle, rec) = BlackboxRecorder::start(
            path,
            RecorderConfig {
                channel_capacity: 4096,
                edge_case_policy: EdgeCasePolicy::new(
                    config.safety.low_confidence_min,
                    config.safety.low_confidence_max,
                ),
            },
        )?;
        Some((handle, rec))
    } else {
        None
    };

    let bb_handle = recorder_pair.as_ref().map(|(h, _)| h.clone());

    let mock_engine = MockInferenceEngine::new(
        "mock-detector",
        vec![Detection {
            class: DetectionClass::Obstacle,
            confidence: 0.88,
            bbox: BoundingBox2D::default(),
            distance_estimate: Some(Meters::new(1.8)),
        }],
    );
    let (perc_handle, perc_worker) =
        PerceptionWorker::spawn(Box::new(mock_engine), PerceptionConfig::default());

    let mut engine = RuntimeEngine::new(
        config.clone(),
        scenario,
        bb_handle,
        Some(perc_handle),
        options.telemetry,
    )?;
    if let Some(rx) = options.operator_rx {
        engine.set_operator_receiver(rx);
    }
    if options.export_csv_path.is_some() {
        engine.enable_csv_collection();
    }

    for step in 0..steps {
        let _ = engine.step_once(step)?;
    }

    let _ = perc_worker.shutdown().await;

    if let Some(csv_path) = options.export_csv_path {
        export_csv(csv_path, engine.csv_rows())?;
    }

    // Ensure all cloned blackbox handles are dropped before awaiting recorder shutdown.
    let report_pose = engine.hardware().ground_pose();
    let final_health = engine.safety().health();
    let min_clearance_m = engine.min_clearance_m;
    let collision_detected = engine.collision_detected;
    let max_abs_pitch_rad = engine.max_abs_pitch_rad;
    let steps_executed = engine.ticks;
    let (mapped_free_cells, mapped_occupied_cells) = engine.mapped_cell_counts();
    let operator_commands_processed = engine.operator_commands_processed();
    let balance_adjustments_applied = engine.balance_adjustments_applied();
    drop(engine);

    let (records_written, edge_cases_tagged) = if let Some((handle, rec)) = recorder_pair {
        drop(handle);
        let stats = rec.shutdown().await?;
        (stats.records_written, stats.edge_cases_tagged)
    } else {
        (0, 0)
    };

    // Suppress unused import warnings when serde defaults are unused.
    let _ = MetersPerSecondSq::new(0.0);

    Ok(SimulationReport {
        robot_name: config.robot.name.clone(),
        mode: config.robot.mode,
        steps_executed,
        final_pose: report_pose,
        final_safety_state: final_health.state,
        active_fault: final_health.active_fault,
        min_clearance_m,
        collision_detected,
        max_abs_pitch_rad,
        records_written,
        edge_cases_tagged,
        mapped_occupied_cells,
        mapped_free_cells,
        operator_commands_processed,
        balance_adjustments_applied,
    })
}

/// Loads an MCAP file via `BlackboxReplayer` and verifies integrity and summary metrics.
pub fn replay_mcap(path: &Path) -> Result<ReplaySummary, RuntimeError> {
    let mut replayer = BlackboxReplayer::open(path)?;
    let total_records = replayer.len();
    let edge_case_count = replayer.edge_cases().len();
    let channels = replayer.channels().len();

    let mut safety_stops = 0usize;
    let mut first_ts = None;
    let mut last_ts = 0u64;
    let mut all_poses_finite = true;

    while let Some((record, _dt)) = replayer.next_with_delta() {
        let ts = record.timestamp().as_u64();
        if first_ts.is_none() {
            first_ts = Some(ts);
        }
        last_ts = ts;
        match record {
            BlackboxRecord::Health(h) if h.state.is_safe_stop() => {
                safety_stops = safety_stops.saturating_add(1);
            }
            BlackboxRecord::Pose { pose, .. }
                if !pose.position.x.is_finite()
                    || !pose.position.y.is_finite()
                    || !pose.position.z.is_finite()
                    || !pose.orientation.yaw.is_finite() =>
            {
                all_poses_finite = false;
            }
            _ => {}
        }
    }

    Ok(ReplaySummary {
        total_records,
        edge_case_count,
        channels,
        safety_stops,
        first_timestamp_ns: first_ts.unwrap_or(0),
        last_timestamp_ns: last_ts,
        all_poses_finite,
    })
}
