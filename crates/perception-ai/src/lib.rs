//! Async ML/AI perception worker with drop-oldest bounded channel for **RustRbo**.
//!
//! Planned implementation: **Milestone 7** (mock backend, optional `ort` ONNX Runtime
//! feature, confidence thresholding, graceful fallback to LiDAR-only mode).

#![cfg_attr(
    not(test),
    deny(clippy::unwrap_used, clippy::expect_used, clippy::panic)
)]

pub use rustrbo_core as core;
