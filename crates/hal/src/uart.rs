//! Fixed-capacity UART/RS485 frame codec and reconnect/timeout link state machine.

use rustrbo_core::locomotion::WheelCommand;
use rustrbo_core::traits::CoreError;
use rustrbo_core::units::TimestampNs;
use serde::{Deserialize, Serialize};

pub const MAX_UART_PAYLOAD: usize = 64;
pub const UART_SYNC_0: u8 = 0xAA;
pub const UART_SYNC_1: u8 = 0x55;
pub const MAX_UART_WIRE_LEN: usize = 5 + MAX_UART_PAYLOAD;

/// Computes a lightweight XOR checksum over a byte slice.
pub fn crc8_xor(bytes: &[u8]) -> u8 {
    let mut acc = 0u8;
    for &b in bytes {
        acc ^= b;
    }
    acc
}

/// Fixed-capacity UART/RS485 binary frame with XOR checksum verification.
#[derive(Copy, Clone, Debug, Eq, PartialEq)]
pub struct UartFrame {
    pub msg_type: u8,
    len: u8,
    payload: [u8; MAX_UART_PAYLOAD],
    pub checksum: u8,
}

impl UartFrame {
    pub fn new(msg_type: u8, data: &[u8]) -> Result<Self, CoreError> {
        if data.len() > MAX_UART_PAYLOAD {
            return Err(CoreError::BufferFull);
        }
        let mut payload = [0u8; MAX_UART_PAYLOAD];
        if let Some(dst) = payload.get_mut(..data.len()) {
            dst.copy_from_slice(data);
        }
        let checksum = msg_type ^ (data.len() as u8) ^ crc8_xor(data);
        Ok(Self {
            msg_type,
            len: data.len() as u8,
            payload,
            checksum,
        })
    }

    pub fn payload(&self) -> &[u8] {
        let count = (self.len as usize).min(MAX_UART_PAYLOAD);
        self.payload.get(..count).unwrap_or(&[])
    }

    pub fn verify_checksum(&self) -> bool {
        let expected = self.msg_type ^ self.len ^ crc8_xor(self.payload());
        expected == self.checksum
    }

    /// Encodes a differential-drive `WheelCommand` as two little-endian `f32` speeds.
    pub fn encode_wheel_command(cmd: &WheelCommand) -> Result<Self, CoreError> {
        let mut buf = [0u8; 8];
        let l = (cmd.left_vel.as_f64() as f32).to_le_bytes();
        let r = (cmd.right_vel.as_f64() as f32).to_le_bytes();
        if let Some(dst) = buf.get_mut(0..4) {
            dst.copy_from_slice(&l);
        }
        if let Some(dst) = buf.get_mut(4..8) {
            dst.copy_from_slice(&r);
        }
        Self::new(0x10, &buf)
    }

    /// Serializes this frame into `[0xAA, 0x55, msg_type, len, payload.., checksum]`.
    pub fn to_wire_bytes(&self, out: &mut [u8]) -> Result<usize, CoreError> {
        let data = self.payload();
        let total = 5 + data.len();
        if out.len() < total {
            return Err(CoreError::BufferFull);
        }
        if let Some(slot) = out.get_mut(0) {
            *slot = UART_SYNC_0;
        }
        if let Some(slot) = out.get_mut(1) {
            *slot = UART_SYNC_1;
        }
        if let Some(slot) = out.get_mut(2) {
            *slot = self.msg_type;
        }
        if let Some(slot) = out.get_mut(3) {
            *slot = self.len;
        }
        if let Some(dst) = out.get_mut(4..4 + data.len()) {
            dst.copy_from_slice(data);
        }
        if let Some(slot) = out.get_mut(4 + data.len()) {
            *slot = self.checksum;
        }
        Ok(total)
    }

    /// Decodes a wire-framed UART packet, returning `(frame, bytes_consumed)`.
    pub fn from_wire_bytes(raw: &[u8]) -> Result<(Self, usize), CoreError> {
        if raw.len() < 5 {
            return Err(CoreError::InvalidInput);
        }
        if raw.first().copied() != Some(UART_SYNC_0) || raw.get(1).copied() != Some(UART_SYNC_1) {
            return Err(CoreError::InvalidInput);
        }
        let msg_type = *raw.get(2).ok_or(CoreError::InvalidInput)?;
        let len_u8 = *raw.get(3).ok_or(CoreError::InvalidInput)?;
        let len = len_u8 as usize;
        if len > MAX_UART_PAYLOAD {
            return Err(CoreError::OutOfRange);
        }
        let total = 5 + len;
        if raw.len() < total {
            return Err(CoreError::InvalidInput);
        }
        let data = raw.get(4..4 + len).ok_or(CoreError::InvalidInput)?;
        let checksum = *raw.get(4 + len).ok_or(CoreError::InvalidInput)?;
        let expected = msg_type ^ len_u8 ^ crc8_xor(data);
        if checksum != expected {
            return Err(CoreError::InvalidInput);
        }
        let frame = Self::new(msg_type, data)?;
        Ok((frame, total))
    }
}

/// Connection lifecycle state for UART/RS485 links.
#[derive(Copy, Clone, Debug, Default, Eq, PartialEq, Hash, Serialize, Deserialize)]
pub enum UartLinkState {
    #[default]
    Disconnected,
    Connecting,
    Connected,
    Reconnecting,
}

/// Configuration for `UartDriver`.
#[derive(Copy, Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct UartConfig {
    pub baud_rate: u32,
    pub timeout_ms: u64,
    pub reconnect_delay_ms: u64,
    pub max_retries: u32,
}

impl Default for UartConfig {
    fn default() -> Self {
        Self {
            baud_rate: 115_200,
            timeout_ms: 100,
            reconnect_delay_ms: 500,
            max_retries: 5,
        }
    }
}

/// Allocation-free UART/RS485 driver state machine.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct UartDriver {
    config: UartConfig,
    state: UartLinkState,
    last_rx: Option<TimestampNs>,
    last_attempt: Option<TimestampNs>,
    retries: u32,
    pub rx_count: u64,
    pub tx_count: u64,
}

impl UartDriver {
    pub const fn new(config: UartConfig) -> Self {
        Self {
            config,
            state: UartLinkState::Disconnected,
            last_rx: None,
            last_attempt: None,
            retries: 0,
            rx_count: 0,
            tx_count: 0,
        }
    }

    #[inline]
    pub const fn state(&self) -> UartLinkState {
        self.state
    }

    #[inline]
    pub const fn retries(&self) -> u32 {
        self.retries
    }

    pub fn connect(&mut self, now: TimestampNs) {
        self.state = UartLinkState::Connecting;
        self.last_attempt = Some(now);
    }

    pub fn on_connected(&mut self, now: TimestampNs) {
        self.state = UartLinkState::Connected;
        self.last_rx = Some(now);
        self.retries = 0;
    }

    pub fn on_frame_received(
        &mut self,
        frame: &UartFrame,
        now: TimestampNs,
    ) -> Result<(), CoreError> {
        if !frame.verify_checksum() {
            return Err(CoreError::InvalidInput);
        }
        self.last_rx = Some(now);
        self.rx_count = self.rx_count.saturating_add(1);
        self.retries = 0;
        self.state = UartLinkState::Connected;
        Ok(())
    }

    pub fn on_error(&mut self, now: TimestampNs) {
        self.retries = self.retries.saturating_add(1);
        self.state = UartLinkState::Reconnecting;
        self.last_attempt = Some(now);
    }

    pub fn poll(&mut self, now: TimestampNs) -> UartLinkState {
        match self.state {
            UartLinkState::Connected => {
                if let Some(prev) = self.last_rx
                    && prev.elapsed_ms(now) > self.config.timeout_ms
                {
                    self.retries = self.retries.saturating_add(1);
                    self.state = UartLinkState::Reconnecting;
                    self.last_attempt = Some(now);
                }
            }
            UartLinkState::Reconnecting | UartLinkState::Disconnected => {
                if self.retries <= self.config.max_retries {
                    let due = match self.last_attempt {
                        Some(prev) => prev.elapsed_ms(now) >= self.config.reconnect_delay_ms,
                        None => true,
                    };
                    if due {
                        self.state = UartLinkState::Connecting;
                        self.last_attempt = Some(now);
                    }
                }
            }
            UartLinkState::Connecting => {}
        }
        self.state
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use rustrbo_core::units::MetersPerSecond;

    #[test]
    fn uart_frame_checksum_and_wheel_encoding() {
        let cmd = WheelCommand {
            timestamp: TimestampNs::from_millis(10),
            left_vel: MetersPerSecond::new(0.5),
            right_vel: MetersPerSecond::new(-0.25),
        };
        let frame = UartFrame::encode_wheel_command(&cmd).expect("encode");
        assert!(frame.verify_checksum());
        assert_eq!(frame.payload().len(), 8);

        let mut corrupt = frame;
        corrupt.checksum ^= 0xFF;
        assert!(!corrupt.verify_checksum());

        let too_big = [0u8; MAX_UART_PAYLOAD + 1];
        assert_eq!(UartFrame::new(1, &too_big), Err(CoreError::BufferFull));
    }

    #[test]
    fn uart_driver_reconnect_and_timeout_lifecycle() {
        let mut drv = UartDriver::new(UartConfig {
            timeout_ms: 80,
            reconnect_delay_ms: 200,
            max_retries: 2,
            ..UartConfig::default()
        });
        drv.connect(TimestampNs::from_millis(0));
        drv.on_connected(TimestampNs::from_millis(10));
        assert_eq!(drv.state(), UartLinkState::Connected);

        // RX timeout -> Reconnecting
        assert_eq!(
            drv.poll(TimestampNs::from_millis(120)),
            UartLinkState::Reconnecting
        );
        // After reconnect delay -> Connecting
        assert_eq!(
            drv.poll(TimestampNs::from_millis(350)),
            UartLinkState::Connecting
        );
        let ok_frame = UartFrame::new(1, &[42]).expect("frame");
        assert!(
            drv.on_frame_received(&ok_frame, TimestampNs::from_millis(360))
                .is_ok()
        );
        assert_eq!(drv.state(), UartLinkState::Connected);
        assert_eq!(drv.retries(), 0);
    }

    #[test]
    fn uart_frame_wire_roundtrip_and_checksum_error() {
        let cmd = WheelCommand {
            timestamp: TimestampNs::from_millis(25),
            left_vel: MetersPerSecond::new(0.75),
            right_vel: MetersPerSecond::new(-0.5),
        };
        let frame = UartFrame::encode_wheel_command(&cmd).expect("encode");
        let mut wire = [0u8; MAX_UART_WIRE_LEN];
        let written = frame.to_wire_bytes(&mut wire).expect("to_wire_bytes");
        assert_eq!(written, 13);

        let (decoded, consumed) =
            UartFrame::from_wire_bytes(&wire[..written]).expect("from_wire_bytes");
        assert_eq!(consumed, written);
        assert_eq!(decoded, frame);

        // Corrupted checksum must fail.
        wire[written - 1] ^= 0x01;
        assert_eq!(
            UartFrame::from_wire_bytes(&wire[..written]),
            Err(CoreError::InvalidInput)
        );
    }
}
