//! Hardware Abstraction Layer (`MockHardware`, SocketCAN MIT BLDC, UART/RS485) for **RustRbo**.
//!
//! Designed as `#![no_std]` with zero heap allocations on System 0 hot paths.

#![no_std]
#![cfg_attr(
    not(test),
    deny(clippy::unwrap_used, clippy::expect_used, clippy::panic)
)]

pub mod can_mit;
pub mod mock;
pub mod uart;

pub use can_mit::{
    CanLinkState, MIT_DISABLE_MOTOR, MIT_ENABLE_MOTOR, MIT_ZERO_POSITION, MitCanFrame,
    MitCanLimits, SocketCanConfig, SocketCanDriver, pack_mit_command, pack_mit_feedback,
    unpack_mit_command, unpack_mit_feedback,
};
pub use mock::{
    MAX_MOCK_OBSTACLES, MockHardware, MockHardwareConfig, ObstacleRect, StairProfile,
};
pub use uart::{
    MAX_UART_PAYLOAD, UartConfig, UartDriver, UartFrame, UartLinkState, crc8_xor,
};
