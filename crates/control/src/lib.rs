//! Locomotion controllers for **RustRbo** (DiffDrive & 12-DOF Quadruped).
//!
//! Planned implementation: **Milestone 3** (DiffDrive forward/inverse kinematics, PID with
//! anti-windup, slew-rate limiter, Quadruped 3-DOF analytical IK, trot gait, stair-climbing
//! step-height & body-pitch adaptation, MIT FOC joint command generator).

#![cfg_attr(
    not(test),
    deny(clippy::unwrap_used, clippy::expect_used, clippy::panic)
)]

pub use rustrbo_core as core;
