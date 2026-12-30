//! Shared error type and subsystem trait contracts.

use crate::geometry::Pose3D;
use crate::locomotion::{ActuatorOutput, LocomotionCommand};
use crate::safety::HealthStatus;
use crate::sensors::{ImuSample, PerceptionFrame};
use crate::units::{Seconds, TimestampNs};
use core::fmt;
use serde::{Deserialize, Serialize};

/// Allocation-free core error enum for System 0 traits.
#[derive(Copy, Clone, Debug, Eq, PartialEq, Hash, Serialize, Deserialize)]
pub enum CoreError {
    InvalidInput,
    OutOfRange,
    NotReady,
    HardwareFault,
    BufferFull,
    Timeout,
}

impl fmt::Display for CoreError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidInput => f.write_str("invalid input"),
            Self::OutOfRange => f.write_str("value out of range"),
            Self::NotReady => f.write_str("subsystem not ready"),
            Self::HardwareFault => f.write_str("hardware fault"),
            Self::BufferFull => f.write_str("fixed buffer full"),
            Self::Timeout => f.write_str("operation timed out"),
        }
    }
}

#[cfg(feature = "std")]
impl std::error::Error for CoreError {}

/// Synchronous sensor interface for System 0 ticks.
pub trait Sensor {
    type Sample;

    fn read(&mut self, now: TimestampNs) -> Result<Self::Sample, CoreError>;
}

/// Synchronous actuator interface with mandatory emergency stop.
pub trait Actuator {
    type Command;

    fn apply(&mut self, cmd: &Self::Command) -> Result<(), CoreError>;
    fn emergency_stop(&mut self) -> Result<(), CoreError>;
}

/// Safety supervisor evaluation contract.
pub trait SafetyCheck {
    fn evaluate(&mut self, now: TimestampNs) -> HealthStatus;
}

/// Locomotion-agnostic controller translating `LocomotionCommand` to hardware commands.
pub trait LocomotionController {
    fn compute(
        &mut self,
        cmd: &LocomotionCommand,
        dt: Seconds,
    ) -> Result<ActuatorOutput, CoreError>;
    fn reset(&mut self);
}

/// State estimator fusing IMU and odometry measurements.
pub trait StateEstimator {
    fn update_imu(&mut self, imu: &ImuSample);
    fn pose(&self) -> Pose3D;
}

/// Abstract ML/AI perception backend (ONNX Runtime, TensorRT, Candle, or mock).
pub trait InferenceEngine {
    fn infer(&mut self, frame_id: u64, now: TimestampNs) -> Result<PerceptionFrame, CoreError>;
    fn model_name(&self) -> &str;
}
