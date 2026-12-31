//! Async ML/AI perception worker with drop-oldest bounded channel for **RustRbo**.
//!
//! Runs `InferenceEngine` implementations asynchronously off System 0,
//! guarantees non-blocking frame submission via a zero-copy `Arc<[u8]>`
//! drop-oldest mailbox, filters low-confidence detections, flags uncertain
//! frames for the MCAP data flywheel, and gracefully degrades to LiDAR-only
//! mode when inference stalls or fails.

#![cfg_attr(
    not(test),
    deny(clippy::unwrap_used, clippy::expect_used, clippy::panic)
)]

pub mod backends;
pub mod pipeline;

pub use backends::{MockInferenceEngine, OnnxEngineConfig, OnnxInferenceEngine};
pub use pipeline::{
    DropOldestReceiver, DropOldestSender, FallbackReason, ImageFrame, PerceptionConfig,
    PerceptionHandle, PerceptionMode, PerceptionOutput, PerceptionWorker, WorkerStats,
    drop_oldest_channel,
};
