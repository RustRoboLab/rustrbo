//! Lightweight Axum HTTP/WebSocket telemetry console and operator control API for **RustRbo**.
//!
//! Exposes `/`, `/health`, `/state`, `/ws`, and operator REST commands
//! (`POST /api/estop`, `/api/reset`, `/api/mode`, `/api/teleop`) backed by a
//! non-blocking `tokio::sync::watch` fanout and bounded command queue.

#![cfg_attr(
    not(test),
    deny(clippy::unwrap_used, clippy::expect_used, clippy::panic)
)]

pub mod dashboard;
pub mod server;

use thiserror::Error;

pub use dashboard::DASHBOARD_HTML;
pub use server::{
    CommandAck, HealthLabel, HealthResponse, ModeRequest, OperatorCommand, OperatorCommandReceiver,
    OperatorMode, RunningTelemetryServer, TelemetryPublisher, TelemetrySnapshot, TelemetryState,
    TeleopRequest, build_router, downsample_lidar_xy, spawn_server,
};

/// Errors produced when binding or running the telemetry server.
#[derive(Debug, Error)]
pub enum TelemetryError {
    #[error("failed to bind TCP listener: {0}")]
    Bind(#[from] std::io::Error),
    #[error("invalid bind address '{addr}': {reason}")]
    InvalidAddress { addr: String, reason: String },
}
