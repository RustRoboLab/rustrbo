//! Safety supervisor FSM, sensor watchdogs, and physical invariant checks for **RustRbo**.
//!
//! Designed for zero heap allocations on System 0 hot paths. Evaluates sensor
//! freshness, tilt limits, battery voltage/current, imminent collision distance,
//! and enforces explicit state transitions before any motion command reaches actuators.

#![no_std]
#![cfg_attr(
    not(test),
    deny(clippy::unwrap_used, clippy::expect_used, clippy::panic)
)]

use rustrbo_core::geometry::OrientationRpy;
use rustrbo_core::locomotion::LocomotionCommand;
use rustrbo_core::safety::{FaultKind, HealthStatus, SafetyState};
use rustrbo_core::sensors::{BatteryState, ImuSample, LaserScan};
use rustrbo_core::traits::SafetyCheck;
use rustrbo_core::units::{
    Amperes, Meters, MetersPerSecond, Radians, RadiansPerSecond, TimestampNs, Volts,
};
use serde::{Deserialize, Serialize};

/// Configurable safety invariants and watchdog timeouts (SI units).
#[derive(Copy, Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SafetyThresholds {
    pub imu_timeout_ms: u64,
    pub lidar_timeout_ms: u64,
    pub odometry_timeout_ms: u64,
    pub heartbeat_timeout_ms: u64,
    pub require_lidar: bool,
    pub max_tilt_roll: Radians,
    pub max_tilt_pitch: Radians,
    pub min_battery_voltage: Volts,
    pub max_battery_current: Amperes,
    pub max_linear_vel: MetersPerSecond,
    pub max_lateral_vel: MetersPerSecond,
    pub max_angular_vel: RadiansPerSecond,
    pub min_collision_distance: Meters,
}

impl Default for SafetyThresholds {
    fn default() -> Self {
        Self {
            imu_timeout_ms: 100,
            lidar_timeout_ms: 200,
            odometry_timeout_ms: 100,
            heartbeat_timeout_ms: 500,
            require_lidar: true,
            max_tilt_roll: Radians::new(0.60),
            max_tilt_pitch: Radians::new(0.60),
            min_battery_voltage: Volts::new(19.8),
            max_battery_current: Amperes::new(40.0),
            max_linear_vel: MetersPerSecond::new(1.5),
            max_lateral_vel: MetersPerSecond::new(0.5),
            max_angular_vel: RadiansPerSecond::new(2.0),
            min_collision_distance: Meters::new(0.25),
        }
    }
}

/// Explicit control events accepted by the safety state machine.
#[derive(Copy, Clone, Debug, Eq, PartialEq, Hash, Serialize, Deserialize)]
pub enum SafetyEvent {
    InitializeComplete,
    RequestIdle,
    RequestAutonomous,
    RequestManualOverride,
    TriggerEmergencyStop,
    ResetEmergencyStop,
    ClearFault,
}

/// Record of the most recent FSM state transition.
#[derive(Copy, Clone, Debug, Eq, PartialEq, Serialize, Deserialize)]
pub struct SafetyTransition {
    pub from: SafetyState,
    pub to: SafetyState,
    pub fault: Option<FaultKind>,
    pub timestamp: TimestampNs,
}

/// Errors returned when an FSM transition violates safety policy.
#[derive(Copy, Clone, Debug, Eq, PartialEq, Hash, Serialize, Deserialize)]
pub enum SafetyError {
    InvalidTransition {
        from: SafetyState,
        event: SafetyEvent,
    },
    FaultActive(FaultKind),
}

/// Allocation-free safety supervisor running inside System 0.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SafetySupervisor {
    thresholds: SafetyThresholds,
    state: SafetyState,
    active_fault: Option<FaultKind>,
    last_update: TimestampNs,
    last_transition: Option<SafetyTransition>,
    imu_last_seen: Option<TimestampNs>,
    lidar_last_seen: Option<TimestampNs>,
    odometry_last_seen: Option<TimestampNs>,
    heartbeat_last_seen: Option<TimestampNs>,
    latest_orientation: Option<OrientationRpy>,
    latest_battery: Option<BatteryState>,
    latest_min_distance: Option<Meters>,
}

impl SafetySupervisor {
    /// Creates a new supervisor starting in `SafetyState::Init`.
    pub const fn new(thresholds: SafetyThresholds) -> Self {
        Self {
            thresholds,
            state: SafetyState::Init,
            active_fault: None,
            last_update: TimestampNs::ZERO,
            last_transition: None,
            imu_last_seen: None,
            lidar_last_seen: None,
            odometry_last_seen: None,
            heartbeat_last_seen: None,
            latest_orientation: None,
            latest_battery: None,
            latest_min_distance: None,
        }
    }

    #[inline]
    pub const fn state(&self) -> SafetyState {
        self.state
    }

    #[inline]
    pub const fn active_fault(&self) -> Option<FaultKind> {
        self.active_fault
    }

    #[inline]
    pub const fn last_transition(&self) -> Option<SafetyTransition> {
        self.last_transition
    }

    #[inline]
    pub const fn thresholds(&self) -> &SafetyThresholds {
        &self.thresholds
    }

    /// Updates IMU freshness and latest attitude measurement.
    pub fn feed_imu(&mut self, sample: &ImuSample) {
        self.imu_last_seen = Some(sample.timestamp);
        self.latest_orientation = Some(sample.orientation);
    }

    /// Updates LiDAR freshness and minimum valid obstacle distance.
    pub fn feed_lidar(&mut self, scan: &LaserScan) {
        self.lidar_last_seen = Some(scan.timestamp);
        self.latest_min_distance = scan.min_valid_range();
    }

    /// Updates odometry freshness timestamp.
    pub fn feed_odometry(&mut self, timestamp: TimestampNs) {
        self.odometry_last_seen = Some(timestamp);
    }

    /// Updates battery telemetry sample.
    pub fn feed_battery(&mut self, battery: &BatteryState) {
        self.latest_battery = Some(*battery);
    }

    /// Updates the navigation/System 1 heartbeat timestamp.
    pub fn feed_heartbeat(&mut self, timestamp: TimestampNs) {
        self.heartbeat_last_seen = Some(timestamp);
    }

    /// Applies an explicit FSM transition event.
    pub fn transition(
        &mut self,
        event: SafetyEvent,
        now: TimestampNs,
    ) -> Result<SafetyState, SafetyError> {
        let current = self.state;
        let next = match (current, event) {
            (_, SafetyEvent::TriggerEmergencyStop) => {
                self.set_state(SafetyState::EmergencyStop, self.active_fault, now);
                return Ok(self.state);
            }
            (SafetyState::Init, SafetyEvent::InitializeComplete) => SafetyState::Idle,
            (SafetyState::Idle, SafetyEvent::RequestAutonomous) => {
                if let Some(fault) = self.detect_fault(now, true) {
                    return Err(SafetyError::FaultActive(fault));
                }
                SafetyState::Autonomous
            }
            (SafetyState::Idle, SafetyEvent::RequestManualOverride) => {
                if let Some(fault) = self.detect_fault(now, false) {
                    return Err(SafetyError::FaultActive(fault));
                }
                SafetyState::ManualOverride
            }
            (SafetyState::Autonomous, SafetyEvent::RequestIdle)
            | (SafetyState::ManualOverride, SafetyEvent::RequestIdle) => SafetyState::Idle,
            (SafetyState::Autonomous, SafetyEvent::RequestManualOverride) => {
                SafetyState::ManualOverride
            }
            (SafetyState::ManualOverride, SafetyEvent::RequestAutonomous) => {
                if let Some(fault) = self.detect_fault(now, true) {
                    return Err(SafetyError::FaultActive(fault));
                }
                SafetyState::Autonomous
            }
            (SafetyState::EmergencyStop, SafetyEvent::ResetEmergencyStop) => {
                if let Some(fault) = self.detect_fault(now, false) {
                    return Err(SafetyError::FaultActive(fault));
                }
                self.active_fault = None;
                SafetyState::Idle
            }
            (SafetyState::Fault, SafetyEvent::ClearFault) => {
                if let Some(fault) = self.detect_fault(now, false) {
                    return Err(SafetyError::FaultActive(fault));
                }
                self.active_fault = None;
                SafetyState::Idle
            }
            _ => {
                return Err(SafetyError::InvalidTransition {
                    from: current,
                    event,
                });
            }
        };

        self.set_state(next, self.active_fault, now);
        Ok(self.state)
    }

    /// Validates that a command has finite velocities and clamps them to configured limits.
    pub fn validate_command(
        &self,
        cmd: &LocomotionCommand,
    ) -> Result<LocomotionCommand, FaultKind> {
        if !cmd.twist.is_finite() {
            return Err(FaultKind::InvalidCommand);
        }
        Ok(self.filter_command(cmd))
    }

    /// Enforces safety gating and velocity limits on a locomotion command.
    ///
    /// Returns a zero-velocity stop command whenever motion is disallowed or
    /// the incoming command contains non-finite values.
    pub fn filter_command(&self, cmd: &LocomotionCommand) -> LocomotionCommand {
        if !self.state.allows_motion() || !cmd.twist.is_finite() {
            return LocomotionCommand::stop(cmd.timestamp);
        }

        let mut safe = *cmd;
        safe.twist.linear_x = safe
            .twist
            .linear_x
            .clamp_abs(self.thresholds.max_linear_vel);
        safe.twist.linear_y = safe
            .twist
            .linear_y
            .clamp_abs(self.thresholds.max_lateral_vel);
        safe.twist.angular_z = safe
            .twist
            .angular_z
            .clamp_abs(self.thresholds.max_angular_vel);
        safe
    }

    /// Returns the current health snapshot without re-evaluating invariants.
    pub const fn health(&self) -> HealthStatus {
        HealthStatus::new(self.state, self.active_fault, self.last_update)
    }

    fn set_state(&mut self, next: SafetyState, fault: Option<FaultKind>, now: TimestampNs) {
        let prev = self.state;
        self.state = next;
        self.active_fault = fault;
        self.last_update = now;
        if prev != next {
            self.last_transition = Some(SafetyTransition {
                from: prev,
                to: next,
                fault,
                timestamp: now,
            });
        }
    }

    fn detect_fault(&self, now: TimestampNs, check_motion_guards: bool) -> Option<FaultKind> {
        let t = &self.thresholds;

        if check_motion_guards {
            match self.heartbeat_last_seen {
                Some(ts) if ts.elapsed_ms(now) > t.heartbeat_timeout_ms => {
                    return Some(FaultKind::WatchdogExpired);
                }
                None => return Some(FaultKind::WatchdogExpired),
                _ => {}
            }

            if is_stale(self.imu_last_seen, now, t.imu_timeout_ms)
                || is_stale(self.odometry_last_seen, now, t.odometry_timeout_ms)
                || (t.require_lidar && is_stale(self.lidar_last_seen, now, t.lidar_timeout_ms))
            {
                return Some(FaultKind::SensorTimeout);
            }
        }

        if let Some(orient) = self.latest_orientation {
            let roll = orient.roll.as_f64();
            let pitch = orient.pitch.as_f64();
            if !roll.is_finite()
                || !pitch.is_finite()
                || orient.roll.abs() > t.max_tilt_roll
                || orient.pitch.abs() > t.max_tilt_pitch
            {
                return Some(FaultKind::ExcessiveTilt);
            }
        }

        if let Some(battery) = self.latest_battery {
            let v = battery.voltage.as_f64();
            let c = battery.current.as_f64();
            if !v.is_finite() || battery.voltage < t.min_battery_voltage {
                return Some(FaultKind::LowBattery);
            }
            if !c.is_finite() || battery.current.abs() > t.max_battery_current {
                return Some(FaultKind::OverCurrent);
            }
        }

        if check_motion_guards
            && let Some(dist) = self.latest_min_distance
            && dist < t.min_collision_distance
        {
            return Some(FaultKind::CollisionImminent);
        }

        None
    }
}

impl SafetyCheck for SafetySupervisor {
    fn evaluate(&mut self, now: TimestampNs) -> HealthStatus {
        self.last_update = now;
        if matches!(self.state, SafetyState::Init | SafetyState::EmergencyStop) {
            return self.health();
        }

        let check_motion = self.state.allows_motion();
        if let Some(fault) = self.detect_fault(now, check_motion) {
            let next_state = match fault {
                FaultKind::CollisionImminent => SafetyState::EmergencyStop,
                _ => SafetyState::Fault,
            };
            self.set_state(next_state, Some(fault), now);
        }

        self.health()
    }
}

#[inline]
fn is_stale(last_seen: Option<TimestampNs>, now: TimestampNs, timeout_ms: u64) -> bool {
    match last_seen {
        Some(ts) => ts.elapsed_ms(now) > timeout_ms,
        None => true,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use rustrbo_core::geometry::{Twist, Vec3};
    use rustrbo_core::locomotion::GaitType;

    fn feed_healthy(sup: &mut SafetySupervisor, ts: TimestampNs) {
        sup.feed_imu(&ImuSample {
            timestamp: ts,
            accel: Vec3::new(0.0, 0.0, 9.81),
            gyro: Vec3::default(),
            orientation: OrientationRpy::default(),
        });
        let mut scan = LaserScan::new(
            ts,
            Radians::new(-1.0),
            Radians::new(0.1),
            Meters::new(0.1),
            Meters::new(10.0),
        );
        scan.push_range(2.5);
        sup.feed_lidar(&scan);
        sup.feed_odometry(ts);
        sup.feed_heartbeat(ts);
        sup.feed_battery(&BatteryState {
            timestamp: ts,
            voltage: Volts::new(24.0),
            current: Amperes::new(3.5),
            state_of_charge: 0.85,
        });
    }

    #[test]
    fn happy_path_fsm_lifecycle() {
        let mut sup = SafetySupervisor::new(SafetyThresholds::default());
        let t0 = TimestampNs::from_millis(100);
        assert_eq!(sup.state(), SafetyState::Init);
        assert_eq!(
            sup.transition(SafetyEvent::RequestAutonomous, t0),
            Err(SafetyError::InvalidTransition {
                from: SafetyState::Init,
                event: SafetyEvent::RequestAutonomous,
            })
        );

        assert_eq!(
            sup.transition(SafetyEvent::InitializeComplete, t0),
            Ok(SafetyState::Idle)
        );
        feed_healthy(&mut sup, t0);
        assert_eq!(
            sup.transition(SafetyEvent::RequestAutonomous, t0),
            Ok(SafetyState::Autonomous)
        );
        assert_eq!(sup.evaluate(t0).state, SafetyState::Autonomous);
        assert_eq!(sup.active_fault(), None);
        assert_eq!(
            sup.transition(SafetyEvent::RequestIdle, t0),
            Ok(SafetyState::Idle)
        );
    }

    #[test]
    fn sensor_timeout_triggers_fault_and_stops_motion() {
        let mut sup = SafetySupervisor::new(SafetyThresholds {
            lidar_timeout_ms: 150,
            ..SafetyThresholds::default()
        });
        let t0 = TimestampNs::from_millis(1_000);
        sup.transition(SafetyEvent::InitializeComplete, t0)
            .expect("to idle");
        feed_healthy(&mut sup, t0);
        sup.transition(SafetyEvent::RequestAutonomous, t0)
            .expect("to auto");

        let t1 = TimestampNs::from_millis(1_200);
        // Keep IMU, odom, and heartbeat fresh while LiDAR drops out.
        sup.feed_imu(&ImuSample {
            timestamp: t1,
            ..ImuSample::default()
        });
        sup.feed_odometry(t1);
        sup.feed_heartbeat(t1);

        let health = sup.evaluate(t1);
        assert_eq!(health.state, SafetyState::Fault);
        assert_eq!(health.active_fault, Some(FaultKind::SensorTimeout));

        let cmd = LocomotionCommand {
            timestamp: t1,
            twist: Twist::new(
                MetersPerSecond::new(1.0),
                MetersPerSecond::new(0.0),
                RadiansPerSecond::new(0.5),
            ),
            body_height: None,
            body_pitch: None,
            step_height: None,
            gait: GaitType::Trot,
        };
        let filtered = sup.filter_command(&cmd);
        assert_eq!(filtered.twist, Twist::ZERO);
    }

    #[test]
    fn tilt_battery_and_collision_invariants() {
        let t0 = TimestampNs::from_millis(500);
        let mut sup = SafetySupervisor::new(SafetyThresholds::default());
        sup.transition(SafetyEvent::InitializeComplete, t0)
            .expect("to idle");
        feed_healthy(&mut sup, t0);
        sup.transition(SafetyEvent::RequestAutonomous, t0)
            .expect("to auto");

        // Tilt fault
        sup.feed_imu(&ImuSample {
            timestamp: t0,
            orientation: OrientationRpy::new(
                Radians::new(0.9),
                Radians::new(0.0),
                Radians::new(0.0),
            ),
            ..ImuSample::default()
        });
        assert_eq!(
            sup.evaluate(t0).active_fault,
            Some(FaultKind::ExcessiveTilt)
        );
        assert_eq!(
            sup.transition(SafetyEvent::ClearFault, t0),
            Err(SafetyError::FaultActive(FaultKind::ExcessiveTilt))
        );

        // Recover tilt, then test low battery
        feed_healthy(&mut sup, t0);
        assert_eq!(
            sup.transition(SafetyEvent::ClearFault, t0),
            Ok(SafetyState::Idle)
        );
        sup.feed_battery(&BatteryState {
            timestamp: t0,
            voltage: Volts::new(18.0),
            current: Amperes::new(2.0),
            state_of_charge: 0.05,
        });
        assert_eq!(sup.evaluate(t0).active_fault, Some(FaultKind::LowBattery));

        // Recover battery, test over-current
        feed_healthy(&mut sup, t0);
        assert_eq!(
            sup.transition(SafetyEvent::ClearFault, t0),
            Ok(SafetyState::Idle)
        );
        sup.feed_battery(&BatteryState {
            timestamp: t0,
            voltage: Volts::new(24.0),
            current: Amperes::new(55.0),
            state_of_charge: 0.8,
        });
        assert_eq!(sup.evaluate(t0).active_fault, Some(FaultKind::OverCurrent));

        // Recover and test imminent collision -> EmergencyStop
        feed_healthy(&mut sup, t0);
        sup.transition(SafetyEvent::ClearFault, t0).expect("clear");
        sup.transition(SafetyEvent::RequestAutonomous, t0)
            .expect("auto");
        let mut close_scan = LaserScan::new(
            t0,
            Radians::new(-0.5),
            Radians::new(0.1),
            Meters::new(0.05),
            Meters::new(10.0),
        );
        close_scan.push_range(0.15);
        sup.feed_lidar(&close_scan);
        let h = sup.evaluate(t0);
        assert_eq!(h.state, SafetyState::EmergencyStop);
        assert_eq!(h.active_fault, Some(FaultKind::CollisionImminent));
    }

    #[test]
    fn command_clamping_and_non_finite_rejection() {
        let t0 = TimestampNs::from_millis(200);
        let mut sup = SafetySupervisor::new(SafetyThresholds::default());
        sup.transition(SafetyEvent::InitializeComplete, t0)
            .expect("to idle");
        feed_healthy(&mut sup, t0);
        sup.transition(SafetyEvent::RequestAutonomous, t0)
            .expect("to auto");

        let fast_cmd = LocomotionCommand {
            timestamp: t0,
            twist: Twist::new(
                MetersPerSecond::new(10.0),
                MetersPerSecond::new(-5.0),
                RadiansPerSecond::new(9.0),
            ),
            body_height: None,
            body_pitch: None,
            step_height: None,
            gait: GaitType::Trot,
        };
        let clamped = sup.validate_command(&fast_cmd).expect("finite cmd");
        assert_eq!(clamped.twist.linear_x.as_f64(), 1.5);
        assert_eq!(clamped.twist.linear_y.as_f64(), -0.5);
        assert_eq!(clamped.twist.angular_z.as_f64(), 2.0);

        let nan_cmd = LocomotionCommand {
            timestamp: t0,
            twist: Twist::new(
                MetersPerSecond::new(f64::NAN),
                MetersPerSecond::new(0.0),
                RadiansPerSecond::new(0.0),
            ),
            ..LocomotionCommand::default()
        };
        assert_eq!(
            sup.validate_command(&nan_cmd),
            Err(FaultKind::InvalidCommand)
        );
        assert_eq!(sup.filter_command(&nan_cmd).twist, Twist::ZERO);
    }

    #[test]
    fn manual_estop_override_from_any_state() {
        let mut sup = SafetySupervisor::new(SafetyThresholds::default());
        let t0 = TimestampNs::from_millis(10);
        assert_eq!(
            sup.transition(SafetyEvent::TriggerEmergencyStop, t0),
            Ok(SafetyState::EmergencyStop)
        );
        feed_healthy(&mut sup, t0);
        assert_eq!(
            sup.transition(SafetyEvent::ResetEmergencyStop, t0),
            Ok(SafetyState::Idle)
        );
        assert_eq!(
            sup.last_transition().map(|tr| (tr.from, tr.to)),
            Some((SafetyState::EmergencyStop, SafetyState::Idle))
        );
    }

    #[test]
    fn watchdog_expiration_halts_autonomous() {
        let mut sup = SafetySupervisor::new(SafetyThresholds {
            heartbeat_timeout_ms: 100,
            ..SafetyThresholds::default()
        });
        let t0 = TimestampNs::from_millis(100);
        sup.transition(SafetyEvent::InitializeComplete, t0)
            .expect("idle");
        feed_healthy(&mut sup, t0);
        sup.transition(SafetyEvent::RequestAutonomous, t0)
            .expect("auto");

        let t1 = TimestampNs::from_millis(250);
        let h = sup.evaluate(t1);
        assert_eq!(h.state, SafetyState::Fault);
        assert_eq!(h.active_fault, Some(FaultKind::WatchdogExpired));
    }
}
