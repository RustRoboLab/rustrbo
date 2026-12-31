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

pub use diff_drive::{DiffDriveController, DiffDriveKinematics, DiffDriveParams};
pub use pid::{PidController, PidParams, SlewRateLimiter};
pub use quadruped::{
    LegAngles, QuadrupedController, QuadrupedGeometry, TrotGaitParams, solve_leg_fk, solve_leg_ik,
};
