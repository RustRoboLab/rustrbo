//! State estimation (wheel odometry, legged contact odometry, EKF, and 2D scan matcher)
//! for **RustRbo**.
//!
//! Designed as `#![no_std]` with zero heap allocations on System 0 hot paths.

#![no_std]
#![cfg_attr(
    not(test),
    deny(clippy::unwrap_used, clippy::expect_used, clippy::panic)
)]

pub mod ekf;
pub mod odometry;
pub mod scan_matcher;

pub use ekf::{EkfConfig, PlanarEkf, STATE_DIM};
pub use odometry::{LegKinematicsParams, LeggedOdometryIntegrator, WheelOdometryIntegrator};
pub use scan_matcher::{OccupancyMapView, ScanMatchConfig, ScanMatchResult, ScanMatcher};
