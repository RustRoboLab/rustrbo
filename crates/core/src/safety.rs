//! Safety supervisor states and fault classifications.

use crate::units::TimestampNs;
use serde::{Deserialize, Serialize};

/// Top-level robot safety finite-state-machine states.
#[derive(Copy, Clone, Debug, Default, Eq, PartialEq, Hash, Serialize, Deserialize)]
pub enum SafetyState {
    #[default]
    Init,
    Idle,
    Autonomous,
    ManualOverride,
    EmergencyStop,
    Fault,
}

impl SafetyState {
    /// Returns `true` when actuators are permitted to apply non-zero motion commands.
    #[inline]
    pub const fn allows_motion(self) -> bool {
        matches!(self, Self::Autonomous | Self::ManualOverride)
    }

    /// Returns `true` when the robot is halted due to safety intervention or fault.
    #[inline]
    pub const fn is_safe_stop(self) -> bool {
        matches!(self, Self::EmergencyStop | Self::Fault)
    }
}

/// Specific fault reason tracked by the safety supervisor.
#[derive(Copy, Clone, Debug, Eq, PartialEq, Hash, Serialize, Deserialize)]
pub enum FaultKind {
    SensorTimeout,
    ExcessiveTilt,
    LowBattery,
    OverCurrent,
    CollisionImminent,
    ActuatorFault,
    InvalidCommand,
    WatchdogExpired,
}

/// Snapshot of system health produced on every System 0 tick.
#[derive(Copy, Clone, Debug, Eq, PartialEq, Serialize, Deserialize)]
pub struct HealthStatus {
    pub state: SafetyState,
    pub active_fault: Option<FaultKind>,
    pub last_update: TimestampNs,
}

impl HealthStatus {
    pub const fn new(
        state: SafetyState,
        active_fault: Option<FaultKind>,
        last_update: TimestampNs,
    ) -> Self {
        Self {
            state,
            active_fault,
            last_update,
        }
    }
}
