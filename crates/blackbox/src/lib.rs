//! Async MCAP record/replay blackbox and edge-case tagger for **RustRbo**.
//!
//! Planned implementation: **Milestone 6** (valid MCAP writer/reader and automatic tagging
//! on low AI confidence or safety supervisor intervention).

#![cfg_attr(
    not(test),
    deny(clippy::unwrap_used, clippy::expect_used, clippy::panic)
)]

pub use rustrbo_core as core;
