//! Typed TOML configuration schema and startup validation for **RustRbo**.
//!
//! Validates robot dimensions, actuator limits, PID gains, sensor extrinsics,
//! safety timeouts, and hardware transport settings before System 0 starts.

#![cfg_attr(
    not(test),
    deny(clippy::unwrap_used, clippy::expect_used, clippy::panic)
)]

use core::f64::consts::FRAC_PI_2;
use std::fs;
use std::path::Path;

use rustrbo_core::geometry::Pose3D;
use rustrbo_core::locomotion::LocomotionMode;
use rustrbo_core::units::{
    Amperes, Meters, MetersPerSecond, MetersPerSecondSq, NewtonMeters, Radians, RadiansPerSecond,
    Volts,
};
use serde::{Deserialize, Serialize};
use thiserror::Error;

/// Errors returned while loading or validating a robot configuration.
#[derive(Debug, Error)]
pub enum ConfigError {
    #[error("failed to read config file '{path}': {source}")]
    Io {
        path: String,
        #[source]
        source: std::io::Error,
    },
    #[error("failed to parse TOML configuration: {0}")]
    Parse(#[from] toml::de::Error),
    #[error("invalid configuration field '{field}': {reason}")]
    Validation {
        field: &'static str,
        reason: &'static str,
    },
}

fn invalid(field: &'static str, reason: &'static str) -> ConfigError {
    ConfigError::Validation { field, reason }
}

/// Top-level robot configuration loaded at startup.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct RobotConfig {
    pub robot: RobotIdentity,
    pub limits: MotionLimits,
    pub safety: SafetyConfig,
    pub extrinsics: SensorExtrinsics,
    pub hardware: HardwareConfig,
    pub diff_drive: Option<DiffDriveConfig>,
    pub quadruped: Option<QuadrupedConfig>,
}

/// Basic robot identity and execution rate.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct RobotIdentity {
    pub name: String,
    pub mode: LocomotionMode,
    pub control_hz: u32,
    pub mass_kg: f64,
}

/// Physical velocity, acceleration, tilt, and collision bounds.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct MotionLimits {
    pub max_linear_vel: MetersPerSecond,
    pub max_lateral_vel: MetersPerSecond,
    pub max_angular_vel: RadiansPerSecond,
    pub max_linear_accel: MetersPerSecondSq,
    pub max_tilt_roll: Radians,
    pub max_tilt_pitch: Radians,
    pub min_collision_distance: Meters,
}

/// Sensor watchdog timeouts, battery bounds, and AI uncertainty thresholds.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SafetyConfig {
    pub imu_timeout_ms: u64,
    pub lidar_timeout_ms: u64,
    pub odometry_timeout_ms: u64,
    pub heartbeat_timeout_ms: u64,
    pub min_battery_voltage: Volts,
    pub max_battery_current: Amperes,
    pub low_confidence_min: f32,
    pub low_confidence_max: f32,
    pub require_lidar: bool,
}

/// Sensor mounting transforms relative to the robot base frame.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SensorExtrinsics {
    pub imu_offset: Pose3D,
    pub lidar_offset: Pose3D,
    pub camera_offset: Pose3D,
}

/// Hardware transport backend selector.
#[derive(Copy, Clone, Debug, Eq, PartialEq, Hash, Serialize, Deserialize)]
pub enum HardwareBackend {
    Mock,
    SocketCan,
    Uart,
}

/// Transport and telemetry server configuration.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct HardwareConfig {
    pub backend: HardwareBackend,
    pub can_interface: Option<String>,
    pub uart_device: Option<String>,
    pub uart_baud: Option<u32>,
    pub telemetry_bind: String,
}

/// PID gains and anti-windup saturation limit.
#[derive(Copy, Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct PidConfig {
    pub kp: f64,
    pub ki: f64,
    pub kd: f64,
    pub integral_limit: f64,
}

/// Geometry and control limits for differential-drive wheeled robots.
#[derive(Copy, Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct DiffDriveConfig {
    pub wheel_radius: Meters,
    pub track_width: Meters,
    pub max_wheel_vel: MetersPerSecond,
    pub pid: PidConfig,
}

/// Geometry, posture, and MIT/FOC actuator limits for 12-DOF quadruped robots.
#[derive(Copy, Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct QuadrupedConfig {
    pub hip_length: Meters,
    pub thigh_length: Meters,
    pub calf_length: Meters,
    pub body_length: Meters,
    pub body_width: Meters,
    pub nominal_body_height: Meters,
    pub min_body_height: Meters,
    pub max_body_height: Meters,
    pub max_step_height: Meters,
    pub max_joint_torque: NewtonMeters,
    pub max_joint_vel: RadiansPerSecond,
    pub default_kp: f32,
    pub default_kd: f32,
}

impl RobotConfig {
    /// Parses and validates a configuration from a TOML string.
    pub fn from_toml_str(input: &str) -> Result<Self, ConfigError> {
        let cfg: Self = toml::from_str(input)?;
        cfg.validate()?;
        Ok(cfg)
    }

    /// Reads, parses, and validates a configuration from a TOML file on disk.
    pub fn from_file(path: impl AsRef<Path>) -> Result<Self, ConfigError> {
        let path_ref = path.as_ref();
        let content = fs::read_to_string(path_ref).map_err(|source| ConfigError::Io {
            path: path_ref.display().to_string(),
            source,
        })?;
        Self::from_toml_str(&content)
    }

    /// Validates all cross-field invariants, SI bounds, and mode-specific parameters.
    pub fn validate(&self) -> Result<(), ConfigError> {
        self.validate_identity()?;
        self.validate_limits()?;
        self.validate_safety()?;
        self.validate_extrinsics()?;
        self.validate_hardware()?;

        match self.robot.mode {
            LocomotionMode::Wheeled => {
                let dd = self
                    .diff_drive
                    .as_ref()
                    .ok_or_else(|| invalid("diff_drive", "required for Wheeled mode"))?;
                validate_diff_drive(dd)?;
            }
            LocomotionMode::Quadruped => {
                let quad = self
                    .quadruped
                    .as_ref()
                    .ok_or_else(|| invalid("quadruped", "required for Quadruped mode"))?;
                validate_quadruped(quad)?;
            }
        }

        Ok(())
    }

    fn validate_identity(&self) -> Result<(), ConfigError> {
        if self.robot.name.trim().is_empty() {
            return Err(invalid("robot.name", "must not be empty"));
        }
        if !(10..=1000).contains(&self.robot.control_hz) {
            return Err(invalid("robot.control_hz", "must be within 10..=1000 Hz"));
        }
        if !self.robot.mass_kg.is_finite() || self.robot.mass_kg <= 0.0 {
            return Err(invalid("robot.mass_kg", "must be finite and > 0"));
        }
        Ok(())
    }

    fn validate_limits(&self) -> Result<(), ConfigError> {
        let l = &self.limits;
        if !l.max_linear_vel.is_finite() || l.max_linear_vel.as_f64() <= 0.0 {
            return Err(invalid("limits.max_linear_vel", "must be finite and > 0"));
        }
        if !l.max_lateral_vel.is_finite() || l.max_lateral_vel.as_f64() < 0.0 {
            return Err(invalid("limits.max_lateral_vel", "must be finite and >= 0"));
        }
        if !l.max_angular_vel.is_finite() || l.max_angular_vel.as_f64() <= 0.0 {
            return Err(invalid("limits.max_angular_vel", "must be finite and > 0"));
        }
        if !l.max_linear_accel.is_finite() || l.max_linear_accel.as_f64() <= 0.0 {
            return Err(invalid("limits.max_linear_accel", "must be finite and > 0"));
        }
        if !l.max_tilt_roll.is_finite()
            || l.max_tilt_roll.as_f64() <= 0.0
            || l.max_tilt_roll.as_f64() >= FRAC_PI_2
        {
            return Err(invalid(
                "limits.max_tilt_roll",
                "must be finite and in (0, pi/2)",
            ));
        }
        if !l.max_tilt_pitch.is_finite()
            || l.max_tilt_pitch.as_f64() <= 0.0
            || l.max_tilt_pitch.as_f64() >= FRAC_PI_2
        {
            return Err(invalid(
                "limits.max_tilt_pitch",
                "must be finite and in (0, pi/2)",
            ));
        }
        if !l.min_collision_distance.is_finite() || l.min_collision_distance.as_f64() < 0.0 {
            return Err(invalid(
                "limits.min_collision_distance",
                "must be finite and >= 0",
            ));
        }
        Ok(())
    }

    fn validate_safety(&self) -> Result<(), ConfigError> {
        let s = &self.safety;
        if s.imu_timeout_ms == 0 {
            return Err(invalid("safety.imu_timeout_ms", "must be > 0"));
        }
        if s.lidar_timeout_ms == 0 {
            return Err(invalid("safety.lidar_timeout_ms", "must be > 0"));
        }
        if s.odometry_timeout_ms == 0 {
            return Err(invalid("safety.odometry_timeout_ms", "must be > 0"));
        }
        if s.heartbeat_timeout_ms == 0 {
            return Err(invalid("safety.heartbeat_timeout_ms", "must be > 0"));
        }
        if !s.min_battery_voltage.is_finite() || s.min_battery_voltage.as_f64() <= 0.0 {
            return Err(invalid(
                "safety.min_battery_voltage",
                "must be finite and > 0",
            ));
        }
        if !s.max_battery_current.is_finite() || s.max_battery_current.as_f64() <= 0.0 {
            return Err(invalid(
                "safety.max_battery_current",
                "must be finite and > 0",
            ));
        }
        if !s.low_confidence_min.is_finite()
            || !s.low_confidence_max.is_finite()
            || s.low_confidence_min < 0.0
            || s.low_confidence_max > 1.0
            || s.low_confidence_min >= s.low_confidence_max
        {
            return Err(invalid(
                "safety.low_confidence_min/max",
                "must satisfy 0.0 <= min < max <= 1.0",
            ));
        }
        Ok(())
    }

    fn validate_extrinsics(&self) -> Result<(), ConfigError> {
        validate_pose3d(&self.extrinsics.imu_offset, "extrinsics.imu_offset")?;
        validate_pose3d(&self.extrinsics.lidar_offset, "extrinsics.lidar_offset")?;
        validate_pose3d(&self.extrinsics.camera_offset, "extrinsics.camera_offset")?;
        Ok(())
    }

    fn validate_hardware(&self) -> Result<(), ConfigError> {
        let h = &self.hardware;
        if h.telemetry_bind.trim().is_empty() {
            return Err(invalid("hardware.telemetry_bind", "must not be empty"));
        }
        match h.backend {
            HardwareBackend::Mock => {}
            HardwareBackend::SocketCan => {
                let valid = h
                    .can_interface
                    .as_deref()
                    .map(|s| !s.trim().is_empty())
                    .unwrap_or(false);
                if !valid {
                    return Err(invalid(
                        "hardware.can_interface",
                        "non-empty interface name required for SocketCan backend",
                    ));
                }
            }
            HardwareBackend::Uart => {
                let dev_valid = h
                    .uart_device
                    .as_deref()
                    .map(|s| !s.trim().is_empty())
                    .unwrap_or(false);
                if !dev_valid {
                    return Err(invalid(
                        "hardware.uart_device",
                        "non-empty device path required for Uart backend",
                    ));
                }
                let baud_valid = h.uart_baud.map(|b| b > 0).unwrap_or(false);
                if !baud_valid {
                    return Err(invalid(
                        "hardware.uart_baud",
                        "positive baud rate required for Uart backend",
                    ));
                }
            }
        }
        Ok(())
    }
}

fn validate_pose3d(pose: &Pose3D, field: &'static str) -> Result<(), ConfigError> {
    let finite = pose.position.x.is_finite()
        && pose.position.y.is_finite()
        && pose.position.z.is_finite()
        && pose.orientation.roll.is_finite()
        && pose.orientation.pitch.is_finite()
        && pose.orientation.yaw.is_finite();
    if !finite {
        return Err(invalid(field, "all pose components must be finite"));
    }
    Ok(())
}

fn validate_diff_drive(dd: &DiffDriveConfig) -> Result<(), ConfigError> {
    if !dd.wheel_radius.is_finite() || dd.wheel_radius.as_f64() <= 0.0 {
        return Err(invalid("diff_drive.wheel_radius", "must be finite and > 0"));
    }
    if !dd.track_width.is_finite() || dd.track_width.as_f64() <= 0.0 {
        return Err(invalid("diff_drive.track_width", "must be finite and > 0"));
    }
    if !dd.max_wheel_vel.is_finite() || dd.max_wheel_vel.as_f64() <= 0.0 {
        return Err(invalid(
            "diff_drive.max_wheel_vel",
            "must be finite and > 0",
        ));
    }
    let pid = &dd.pid;
    if !pid.kp.is_finite()
        || !pid.ki.is_finite()
        || !pid.kd.is_finite()
        || !pid.integral_limit.is_finite()
        || pid.kp < 0.0
        || pid.ki < 0.0
        || pid.kd < 0.0
        || pid.integral_limit < 0.0
    {
        return Err(invalid(
            "diff_drive.pid",
            "gains and integral_limit must be finite and >= 0",
        ));
    }
    Ok(())
}

fn validate_quadruped(q: &QuadrupedConfig) -> Result<(), ConfigError> {
    if !q.hip_length.is_finite() || q.hip_length.as_f64() <= 0.0 {
        return Err(invalid("quadruped.hip_length", "must be finite and > 0"));
    }
    if !q.thigh_length.is_finite() || q.thigh_length.as_f64() <= 0.0 {
        return Err(invalid("quadruped.thigh_length", "must be finite and > 0"));
    }
    if !q.calf_length.is_finite() || q.calf_length.as_f64() <= 0.0 {
        return Err(invalid("quadruped.calf_length", "must be finite and > 0"));
    }
    if !q.body_length.is_finite() || q.body_length.as_f64() <= 0.0 {
        return Err(invalid("quadruped.body_length", "must be finite and > 0"));
    }
    if !q.body_width.is_finite() || q.body_width.as_f64() <= 0.0 {
        return Err(invalid("quadruped.body_width", "must be finite and > 0"));
    }
    let max_reach = q.thigh_length.as_f64() + q.calf_length.as_f64();
    if !q.min_body_height.is_finite()
        || !q.nominal_body_height.is_finite()
        || !q.max_body_height.is_finite()
        || q.min_body_height.as_f64() <= 0.0
        || q.min_body_height > q.nominal_body_height
        || q.nominal_body_height > q.max_body_height
        || q.max_body_height.as_f64() >= max_reach
    {
        return Err(invalid(
            "quadruped.body_height",
            "must satisfy 0 < min <= nominal <= max < thigh + calf",
        ));
    }
    if !q.max_step_height.is_finite()
        || q.max_step_height.as_f64() <= 0.0
        || q.max_step_height > q.calf_length
    {
        return Err(invalid(
            "quadruped.max_step_height",
            "must satisfy 0 < max_step_height <= calf_length",
        ));
    }
    if !q.max_joint_torque.is_finite() || q.max_joint_torque.as_f64() <= 0.0 {
        return Err(invalid(
            "quadruped.max_joint_torque",
            "must be finite and > 0",
        ));
    }
    if !q.max_joint_vel.is_finite() || q.max_joint_vel.as_f64() <= 0.0 {
        return Err(invalid("quadruped.max_joint_vel", "must be finite and > 0"));
    }
    if !q.default_kp.is_finite()
        || !q.default_kd.is_finite()
        || q.default_kp < 0.0
        || q.default_kd < 0.0
    {
        return Err(invalid(
            "quadruped.default_kp/kd",
            "must be finite and >= 0",
        ));
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::PathBuf;

    fn sample_path(name: &str) -> PathBuf {
        PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("..")
            .join("..")
            .join("configs")
            .join(name)
    }

    #[test]
    fn loads_sample_diffdrive_config() {
        let cfg = RobotConfig::from_file(sample_path("robot_sim_diffdrive.toml"))
            .expect("valid diffdrive config");
        assert_eq!(cfg.robot.mode, LocomotionMode::Wheeled);
        assert!(cfg.diff_drive.is_some());
        assert_eq!(cfg.hardware.backend, HardwareBackend::Mock);
    }

    #[test]
    fn loads_sample_quadruped_config() {
        let cfg = RobotConfig::from_file(sample_path("robot_sim_quadruped.toml"))
            .expect("valid quadruped config");
        assert_eq!(cfg.robot.mode, LocomotionMode::Quadruped);
        assert!(cfg.quadruped.is_some());
        assert_eq!(cfg.robot.control_hz, 100);
    }

    #[test]
    fn rejects_invalid_wheel_radius_and_missing_section() {
        let mut cfg = RobotConfig::from_file(sample_path("robot_sim_diffdrive.toml"))
            .expect("valid diffdrive config");
        if let Some(dd) = cfg.diff_drive.as_mut() {
            dd.wheel_radius = Meters::new(0.0);
        }
        assert!(cfg.validate().is_err());

        cfg.diff_drive = None;
        assert!(cfg.validate().is_err());
    }

    #[test]
    fn rejects_invalid_quadruped_heights_and_step() {
        let mut cfg = RobotConfig::from_file(sample_path("robot_sim_quadruped.toml"))
            .expect("valid quadruped config");
        if let Some(q) = cfg.quadruped.as_mut() {
            q.max_body_height = Meters::new(0.95); // exceeds thigh + calf
        }
        assert!(cfg.validate().is_err());

        let mut cfg2 = RobotConfig::from_file(sample_path("robot_sim_quadruped.toml"))
            .expect("valid quadruped config");
        if let Some(q) = cfg2.quadruped.as_mut() {
            q.max_step_height = Meters::new(0.45); // exceeds calf_length
        }
        assert!(cfg2.validate().is_err());
    }

    #[test]
    fn rejects_socketcan_without_interface_and_uart_without_baud() {
        let mut cfg = RobotConfig::from_file(sample_path("robot_sim_quadruped.toml"))
            .expect("valid quadruped config");
        cfg.hardware.backend = HardwareBackend::SocketCan;
        cfg.hardware.can_interface = None;
        assert!(cfg.validate().is_err());

        cfg.hardware.can_interface = Some("can0".to_string());
        assert!(cfg.validate().is_ok());

        cfg.hardware.backend = HardwareBackend::Uart;
        cfg.hardware.uart_device = Some("/dev/ttyUSB0".to_string());
        cfg.hardware.uart_baud = Some(0);
        assert!(cfg.validate().is_err());

        cfg.hardware.uart_baud = Some(115_200);
        assert!(cfg.validate().is_ok());
    }

    #[test]
    fn rejects_invalid_safety_bounds() {
        let mut cfg = RobotConfig::from_file(sample_path("robot_sim_diffdrive.toml"))
            .expect("valid diffdrive config");
        cfg.safety.low_confidence_min = 0.7;
        cfg.safety.low_confidence_max = 0.5;
        assert!(cfg.validate().is_err());

        cfg.safety.low_confidence_min = 0.3;
        cfg.safety.low_confidence_max = 0.6;
        cfg.limits.max_tilt_roll = Radians::new(1.8); // >= pi/2
        assert!(cfg.validate().is_err());
    }
}
