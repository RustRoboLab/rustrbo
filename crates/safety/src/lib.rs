//! Safety supervisor FSM, sensor watchdogs, and physical invariant checks for **RustRbo**.
//!
//! Planned implementation: **Milestone 2** (`Init`/`Idle`/`Autonomous`/`ManualOverride`/
//! `EmergencyStop`/`Fault`, sensor timeouts, tilt/battery/velocity limits).

#![cfg_attr(
    not(test),
    deny(clippy::unwrap_used, clippy::expect_used, clippy::panic)
)]

pub use rustrbo_core as core;
