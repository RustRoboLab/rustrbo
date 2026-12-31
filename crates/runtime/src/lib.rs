//! Single-binary runtime library for **RustRbo**.
//!
//! Composes the deterministic System 0 loop (`safety`, `estimation`, `control`,
//! `hal`) with asynchronous System 1/2 services (`planning`, `perception-ai`,
//! `blackbox`, `telemetry`).

#![cfg_attr(
    not(test),
    deny(clippy::unwrap_used, clippy::expect_used, clippy::panic)
)]

pub mod cli;
pub mod engine;

pub use cli::{CliArgs, parse_args};
pub use engine::{
    ReplaySummary, RuntimeEngine, RuntimeError, SimulationReport, SimulationScenario, replay_mcap,
    run_headless_sil,
};
