//! Single-binary runtime entrypoint for **RustRbo**.
//!
//! Planned implementation: **Milestone 10** (System 0 50–100 Hz deterministic tick loop,
//! System 1 async Tokio tasks, `--config`, `--sim-steps`, `--record`, `--replay`).

#![cfg_attr(
    not(test),
    deny(clippy::unwrap_used, clippy::expect_used, clippy::panic)
)]

use rustrbo_core::safety::SafetyState;

fn main() {
    let initial_state = SafetyState::Init;
    println!(
        "RustRbo v{} — workspace ready (initial safety state: {:?})",
        env!("CARGO_PKG_VERSION"),
        initial_state
    );
}
