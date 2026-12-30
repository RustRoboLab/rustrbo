//! Hardware Abstraction Layer (Mock SIL, SocketCAN MIT BLDC, UART/RS485) for **RustRbo**.
//!
//! Planned implementation: **Milestone 8** (`MockHardware` for DiffDrive & Quadruped,
//! MIT 8-byte CAN frame packing/unpacking, UART/RS485 reconnect state machines).

#![cfg_attr(
    not(test),
    deny(clippy::unwrap_used, clippy::expect_used, clippy::panic)
)]

pub use rustrbo_core as core;
