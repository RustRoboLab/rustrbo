//! Core `no_std`-compatible types, SI units, geometry, locomotion messages,
//! sensor frames, safety states, and subsystem traits for **RustRbo**.

#![no_std]
#![cfg_attr(
    not(test),
    deny(clippy::unwrap_used, clippy::expect_used, clippy::panic)
)]

#[cfg(feature = "alloc")]
extern crate alloc;
#[cfg(feature = "std")]
extern crate std;

pub mod geometry;
pub mod locomotion;
pub mod safety;
pub mod sensors;
pub mod traits;
pub mod units;

pub mod prelude {
    pub use crate::geometry::{
        OrientationRpy, Pose2D, Pose3D, Twist, Vec2, Vec3, normalize_angle,
    };
    pub use crate::locomotion::{
        ActuatorOutput, FootContact, GaitType, JointCommand, JointId, JointRole, JointState,
        LegId, LocomotionCommand, LocomotionMode, NUM_LEGS, NUM_QUADRUPED_JOINTS, QuadrupedCommand,
        QuadrupedState, WheelCommand, WheelOdometry,
    };
    pub use crate::safety::{FaultKind, HealthStatus, SafetyState};
    pub use crate::sensors::{
        BatteryState, BoundingBox2D, Detection, DetectionClass, ImuSample, LaserScan,
        MAX_DETECTIONS, MAX_LASER_RAYS, PerceptionFrame,
    };
    pub use crate::traits::{
        Actuator, CoreError, InferenceEngine, LocomotionController, SafetyCheck, Sensor,
        StateEstimator,
    };
    pub use crate::units::{
        Amperes, Meters, MetersPerSecond, MetersPerSecondSq, NewtonMeters, Radians,
        RadiansPerSecond, Seconds, TimestampNs, Volts,
    };
}
