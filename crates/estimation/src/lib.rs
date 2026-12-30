//! State estimation (wheel odometry, legged contact odometry, EKF) for **RustRbo**.
//!
//! Planned implementation: **Milestone 4** (EKF fusing odometry with IMU samples).

#![cfg_attr(
    not(test),
    deny(clippy::unwrap_used, clippy::expect_used, clippy::panic)
)]

pub use rustrbo_core as core;
