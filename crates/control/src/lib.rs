//! Locomotion controllers for **RustRbo** (`DiffDrive` & 12-DOF `Quadruped`).
//!
//! Designed as `#![no_std]` with zero heap allocations on System 0 hot paths.

#![no_std]
#![cfg_attr(
    not(test),
    deny(clippy::unwrap_used, clippy::expect_used, clippy::panic)
)]

pub mod diff_drive;
pub mod pid;
pub mod quadruped;
pub mod quadruped_dynamics;

pub use diff_drive::{DiffDriveController, DiffDriveKinematics, DiffDriveParams};
pub use pid::{PidController, PidParams, SlewRateLimiter};
pub use quadruped::{
    LegAngles, QuadrupedController, QuadrupedGeometry, TrotGaitParams, solve_leg_fk, solve_leg_ik,
};
pub use quadruped_dynamics::{
    BalanceGains, BodyBalanceController, ContactAdaptationConfig, LegContactAdaptState,
    StairContactAdapter, zero_impact_horizontal_blend, zero_impact_swing_vz, zero_impact_swing_z,
};
