//! Lightweight Axum HTTP/WebSocket telemetry and diagnostics dashboard for **RustRbo**.
//!
//! Exposes `/health`, `/state`, `/ws`, and an embedded single-page dashboard at `/`
//! backed by a non-blocking `tokio::sync::watch` fanout channel.

#![cfg_attr(
    not(test),
    deny(clippy::unwrap_used, clippy::expect_used, clippy::panic)
)]

pub mod dashboard;
pub mod server;

use thiserror::Error;

pub use dashboard::DASHBOARD_HTML;
pub use server::{
    HealthResponse, RunningTelemetryServer, TelemetryPublisher, TelemetrySnapshot, TelemetryState,
    build_router, spawn_server,
};

/// Errors produced when binding or running the telemetry server.
#[derive(Debug, Error)]
pub enum TelemetryError {
    #[error("failed to bind TCP listener: {0}")]
    Bind(#[from] std::io::Error),
    #[error("invalid bind address '{addr}': {reason}")]
    InvalidAddress { addr: String, reason: String },
}
