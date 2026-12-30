//! Global/local path planning, stair-step feasibility, and Behavior Trees for **RustRbo**.
//!
//! Planned implementation: **Milestone 5** (2D Occupancy Grid, A*, DWA, elevation/stair
//! step check, System 2 Behavior Tree skeleton).

#![cfg_attr(
    not(test),
    deny(clippy::unwrap_used, clippy::expect_used, clippy::panic)
)]

pub use rustrbo_core as core;
