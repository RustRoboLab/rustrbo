//! Typed TOML configuration schema and startup validation for **RustRbo**.
//!
//! Planned implementation: **Milestone 2** (`configs/robot_sim_diffdrive.toml`,
//! `configs/robot_sim_quadruped.toml`, range/extrinsic validation).

#![cfg_attr(
    not(test),
    deny(clippy::unwrap_used, clippy::expect_used, clippy::panic)
)]

pub use rustrbo_core as core;
