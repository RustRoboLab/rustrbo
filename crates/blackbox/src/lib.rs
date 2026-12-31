//! Async MCAP record/replay blackbox and automatic edge-case tagger for **RustRbo**.
//!
//! Writes standard MCAP v0 records asynchronously off the System 0 hot path,
//! automatically tags uncertain AI detections and safety interventions as edge
//! cases, and provides deterministic offline replay.

#![cfg_attr(
    not(test),
    deny(clippy::unwrap_used, clippy::expect_used, clippy::panic)
)]

pub mod mcap_wire;
pub mod recorder;
pub mod records;

use thiserror::Error;

pub use mcap_wire::{MCAP_MAGIC, McapContents, McapWriter, read_mcap_bytes, read_mcap_file};
pub use recorder::{
    BlackboxHandle, BlackboxRecorder, BlackboxReplayer, RecorderConfig, RecorderStats,
};
pub use records::{BlackboxRecord, EdgeCasePolicy, EdgeCaseReason, EdgeCaseTag};

/// Errors emitted by blackbox recording or MCAP replay.
#[derive(Debug, Error)]
pub enum BlackboxError {
    #[error("I/O error: {0}")]
    Io(#[from] std::io::Error),
    #[error("serialization error: {0}")]
    Serialize(#[from] serde_json::Error),
    #[error("corrupt MCAP stream: {0}")]
    CorruptMcap(String),
    #[error("blackbox recorder channel is closed")]
    ChannelClosed,
    #[error("blackbox background task failed: {0}")]
    TaskJoin(String),
}
