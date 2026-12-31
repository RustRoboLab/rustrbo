//! Hardware Abstraction Layer (`MockHardware`, SocketCAN MIT BLDC, UART/RS485,
//! LD19 LiDAR codec, and WT901 IMU codec) for **RustRbo**.
//!
//! Designed as `#![no_std]` with zero heap allocations on System 0 hot paths.

#![no_std]
#![cfg_attr(
    not(test),
    deny(clippy::unwrap_used, clippy::expect_used, clippy::panic)
)]

pub mod can_mit;
pub mod imu_codec;
pub mod lidar_codec;
pub mod mock;
pub mod pipelines;
pub mod uart;

pub use can_mit::{
    CanBus, CanLinkState, LoopbackCanBus, MIT_DISABLE_MOTOR, MIT_ENABLE_MOTOR, MIT_ZERO_POSITION,
    MitCanFrame, MitCanLimits, SocketCanConfig, SocketCanDriver, pack_mit_command,
    pack_mit_feedback, unpack_mit_command, unpack_mit_feedback,
};
pub use imu_codec::{
    WT901_HEADER, WT901_PACKET_LEN, WT901_TYPE_ACCEL, WT901_TYPE_ANGLE, WT901_TYPE_GYRO,
    Wt901Assembler, Wt901Packet, encode_wt901_packet, parse_wt901_packet, wt901_checksum,
};
pub use lidar_codec::{
    LD19_HEADER, LD19_PACKET_LEN, LD19_POINTS_PER_PACKET, LD19_VER_LEN, Ld19Packet, Ld19Point,
    Ld19ScanAssembler, encode_ld19_packet, ld19_crc8, parse_ld19_packet,
};
pub use mock::{
    DynamicObstacle, MAX_DYNAMIC_OBSTACLES, MAX_MOCK_OBSTACLES, MockHardware, MockHardwareConfig,
    ObstacleRect, SensorNoiseConfig, StairProfile,
};
pub use pipelines::{
    DiffDriveUartController, Ld19SerialPipeline, LoopbackSerialPort, QuadrupedCanBusController,
    SerialPort, Wt901SerialPipeline,
};
pub use uart::{
    MAX_UART_PAYLOAD, MAX_UART_WIRE_LEN, UART_SYNC_0, UART_SYNC_1, UartConfig, UartDriver,
    UartFrame, UartLinkState, crc8_xor,
};
