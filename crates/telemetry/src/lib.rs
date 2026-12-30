//! Lightweight Axum HTTP/WebSocket telemetry and diagnostics dashboard for **RustRbo**.
//!
//! Planned implementation: **Milestone 9** (`/health`, `/state`, `/ws`, embedded HTML/JS).

#![cfg_attr(
    not(test),
    deny(clippy::unwrap_used, clippy::expect_used, clippy::panic)
)]

pub use rustrbo_core as core;
