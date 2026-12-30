//! Locomotion-agnostic contracts supporting both wheeled (`DiffDrive`)
//! and 12-DOF BLDC CAN `Quadruped` (walking & stair-climbing) robots.

use crate::geometry::Twist;
use crate::units::{
    Meters, MetersPerSecond, NewtonMeters, Radians, RadiansPerSecond, TimestampNs,
};
use serde::{Deserialize, Serialize};

pub const NUM_LEGS: usize = 4;
pub const JOINTS_PER_LEG: usize = 3;
pub const NUM_QUADRUPED_JOINTS: usize = NUM_LEGS * JOINTS_PER_LEG;

/// Supported locomotion backends.
#[derive(Copy, Clone, Debug, Default, Eq, PartialEq, Hash, Serialize, Deserialize)]
pub enum LocomotionMode {
    #[default]
    Wheeled,
    Quadruped,
}

/// High-level quadruped gait selector.
#[derive(Copy, Clone, Debug, Default, Eq, PartialEq, Hash, Serialize, Deserialize)]
pub enum GaitType {
    #[default]
    Stand,
    Trot,
    Crawl,
    StairClimb,
}

/// Quadruped leg identifier.
#[derive(Copy, Clone, Debug, Eq, PartialEq, Hash, Serialize, Deserialize)]
pub enum LegId {
    FrontLeft,
    FrontRight,
    RearLeft,
    RearRight,
}

impl LegId {
    pub const ALL: [Self; NUM_LEGS] = [
        Self::FrontLeft,
        Self::FrontRight,
        Self::RearLeft,
        Self::RearRight,
    ];

    #[inline]
    pub const fn index(self) -> usize {
        match self {
            Self::FrontLeft => 0,
            Self::FrontRight => 1,
            Self::RearLeft => 2,
            Self::RearRight => 3,
        }
    }
}

/// Joint role within a 3-DOF quadruped leg.
#[derive(Copy, Clone, Debug, Eq, PartialEq, Hash, Serialize, Deserialize)]
pub enum JointRole {
    HipAbduction,
    Thigh,
    Calf,
}

impl JointRole {
    pub const ALL: [Self; JOINTS_PER_LEG] = [Self::HipAbduction, Self::Thigh, Self::Calf];

    #[inline]
    pub const fn index(self) -> usize {
        match self {
            Self::HipAbduction => 0,
            Self::Thigh => 1,
            Self::Calf => 2,
        }
    }
}

/// Unique identifier for one of the 12 quadruped actuators.
#[derive(Copy, Clone, Debug, Eq, PartialEq, Hash, Serialize, Deserialize)]
pub struct JointId {
    pub leg: LegId,
    pub role: JointRole,
}

impl JointId {
    #[inline]
    pub const fn new(leg: LegId, role: JointRole) -> Self {
        Self { leg, role }
    }

    /// Canonical flat motor index in `0..12`.
    #[inline]
    pub const fn motor_index(self) -> u8 {
        (self.leg.index() * JOINTS_PER_LEG + self.role.index()) as u8
    }

    /// Returns the `JointId` corresponding to a canonical index in `0..12`.
    pub const fn from_motor_index(index: u8) -> Option<Self> {
        let leg = match index / 3 {
            0 => LegId::FrontLeft,
            1 => LegId::FrontRight,
            2 => LegId::RearLeft,
            3 => LegId::RearRight,
            _ => return None,
        };
        let role = match index % 3 {
            0 => JointRole::HipAbduction,
            1 => JointRole::Thigh,
            2 => JointRole::Calf,
            _ => return None,
        };
        Some(Self { leg, role })
    }
}

/// Measured state of a single proprioceptive actuator.
#[derive(Copy, Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct JointState {
    pub id: JointId,
    pub position: Radians,
    pub velocity: RadiansPerSecond,
    pub torque: NewtonMeters,
    pub temperature_c: f32,
}

impl JointState {
    pub const fn zeroed(id: JointId) -> Self {
        Self {
            id,
            position: Radians(0.0),
            velocity: RadiansPerSecond(0.0),
            torque: NewtonMeters(0.0),
            temperature_c: 25.0,
        }
    }
}

/// MIT/FOC impedance control command for a BLDC quadruped actuator.
#[derive(Copy, Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct JointCommand {
    pub id: JointId,
    pub target_position: Radians,
    pub target_velocity: RadiansPerSecond,
    pub feedforward_torque: NewtonMeters,
    pub kp: f32,
    pub kd: f32,
}

impl JointCommand {
    pub const fn zero_torque(id: JointId) -> Self {
        Self {
            id,
            target_position: Radians(0.0),
            target_velocity: RadiansPerSecond(0.0),
            feedforward_torque: NewtonMeters(0.0),
            kp: 0.0,
            kd: 0.0,
        }
    }

    pub const fn damping(id: JointId, kd: f32) -> Self {
        Self {
            id,
            target_position: Radians(0.0),
            target_velocity: RadiansPerSecond(0.0),
            feedforward_torque: NewtonMeters(0.0),
            kp: 0.0,
            kd,
        }
    }
}

/// Foot contact measurement for legged odometry and stair stabilization.
#[derive(Copy, Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct FootContact {
    pub leg: LegId,
    pub in_contact: bool,
    pub normal_force_n: f32,
}

/// Complete 12-DOF quadruped sensor snapshot.
#[derive(Copy, Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct QuadrupedState {
    pub timestamp: TimestampNs,
    pub joints: [JointState; NUM_QUADRUPED_JOINTS],
    pub contacts: [FootContact; NUM_LEGS],
}

/// Complete 12-DOF quadruped actuator command frame.
#[derive(Copy, Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct QuadrupedCommand {
    pub timestamp: TimestampNs,
    pub joints: [JointCommand; NUM_QUADRUPED_JOINTS],
}

impl QuadrupedCommand {
    /// Safe zero-torque command for all 12 actuators.
    pub const fn zero_torque(timestamp: TimestampNs) -> Self {
        Self {
            timestamp,
            joints: [
                JointCommand::zero_torque(JointId::new(LegId::FrontLeft, JointRole::HipAbduction)),
                JointCommand::zero_torque(JointId::new(LegId::FrontLeft, JointRole::Thigh)),
                JointCommand::zero_torque(JointId::new(LegId::FrontLeft, JointRole::Calf)),
                JointCommand::zero_torque(JointId::new(LegId::FrontRight, JointRole::HipAbduction)),
                JointCommand::zero_torque(JointId::new(LegId::FrontRight, JointRole::Thigh)),
                JointCommand::zero_torque(JointId::new(LegId::FrontRight, JointRole::Calf)),
                JointCommand::zero_torque(JointId::new(LegId::RearLeft, JointRole::HipAbduction)),
                JointCommand::zero_torque(JointId::new(LegId::RearLeft, JointRole::Thigh)),
                JointCommand::zero_torque(JointId::new(LegId::RearLeft, JointRole::Calf)),
                JointCommand::zero_torque(JointId::new(LegId::RearRight, JointRole::HipAbduction)),
                JointCommand::zero_torque(JointId::new(LegId::RearRight, JointRole::Thigh)),
                JointCommand::zero_torque(JointId::new(LegId::RearRight, JointRole::Calf)),
            ],
        }
    }
}

/// Wheel encoder odometry sample for differential-drive robots.
#[derive(Copy, Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct WheelOdometry {
    pub timestamp: TimestampNs,
    pub left_vel: MetersPerSecond,
    pub right_vel: MetersPerSecond,
    pub left_dist: Meters,
    pub right_dist: Meters,
}

/// Target wheel velocities for differential-drive robots.
#[derive(Copy, Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct WheelCommand {
    pub timestamp: TimestampNs,
    pub left_vel: MetersPerSecond,
    pub right_vel: MetersPerSecond,
}

impl WheelCommand {
    pub const fn stop(timestamp: TimestampNs) -> Self {
        Self {
            timestamp,
            left_vel: MetersPerSecond(0.0),
            right_vel: MetersPerSecond(0.0),
        }
    }
}

/// Locomotion-agnostic command produced by planning or teleoperation.
#[derive(Copy, Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct LocomotionCommand {
    pub timestamp: TimestampNs,
    pub twist: Twist,
    pub body_height: Option<Meters>,
    pub body_pitch: Option<Radians>,
    pub step_height: Option<Meters>,
    pub gait: GaitType,
}

impl LocomotionCommand {
    pub const fn stop(timestamp: TimestampNs) -> Self {
        Self {
            timestamp,
            twist: Twist::ZERO,
            body_height: None,
            body_pitch: None,
            step_height: None,
            gait: GaitType::Stand,
        }
    }
}

/// Low-level actuator command emitted by a `LocomotionController`.
///
/// Boxing the `Quadruped` variant is intentionally avoided so this type stays
/// `Copy` and allocation-free on the `no_std` System 0 hot path.
#[allow(clippy::large_enum_variant)]
#[derive(Copy, Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum ActuatorOutput {
    Wheels(WheelCommand),
    Quadruped(QuadrupedCommand),
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn joint_indices_are_unique_and_reversible() {
        let mut seen = [false; NUM_QUADRUPED_JOINTS];
        for leg in LegId::ALL {
            for role in JointRole::ALL {
                let id = JointId::new(leg, role);
                let idx = id.motor_index();
                assert!((idx as usize) < NUM_QUADRUPED_JOINTS);
                assert!(!seen[idx as usize]);
                seen[idx as usize] = true;
                assert_eq!(JointId::from_motor_index(idx), Some(id));
            }
        }
        assert!(seen.iter().all(|&s| s));
        assert_eq!(JointId::from_motor_index(12), None);
    }
}
