//! MIT/FOC 8-byte BLDC actuator CAN frame packing/unpacking and SocketCAN link state machine.

use rustrbo_core::locomotion::{JointCommand, JointId, JointState};
use rustrbo_core::traits::CoreError;
use rustrbo_core::units::{NewtonMeters, Radians, RadiansPerSecond, TimestampNs};
use serde::{Deserialize, Serialize};

/// Special 8-byte MIT protocol command to enter motor control mode.
pub const MIT_ENABLE_MOTOR: [u8; 8] = [0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFC];
/// Special 8-byte MIT protocol command to exit motor control mode (freewheel).
pub const MIT_DISABLE_MOTOR: [u8; 8] = [0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFD];
/// Special 8-byte MIT protocol command to zero the actuator mechanical encoder.
pub const MIT_ZERO_POSITION: [u8; 8] = [0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFE];

/// Quantization bounds for MIT-protocol BLDC CAN actuators.
#[derive(Copy, Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct MitCanLimits {
    pub p_min: f64,
    pub p_max: f64,
    pub v_min: f64,
    pub v_max: f64,
    pub kp_min: f64,
    pub kp_max: f64,
    pub kd_min: f64,
    pub kd_max: f64,
    pub t_min: f64,
    pub t_max: f64,
}

impl Default for MitCanLimits {
    fn default() -> Self {
        Self {
            p_min: -12.5,
            p_max: 12.5,
            v_min: -45.0,
            v_max: 45.0,
            kp_min: 0.0,
            kp_max: 500.0,
            kd_min: 0.0,
            kd_max: 5.0,
            t_min: -24.0,
            t_max: 24.0,
        }
    }
}

/// Raw 8-byte CAN 2.0A frame for MIT BLDC actuators.
#[derive(Copy, Clone, Debug, Default, Eq, PartialEq, Serialize, Deserialize)]
pub struct MitCanFrame {
    pub can_id: u16,
    pub data: [u8; 8],
}

/// Hardware-independent CAN bus transport trait for zero-alloc System 0 loops.
pub trait CanBus {
    fn send_frame(&mut self, frame: &MitCanFrame) -> Result<(), CoreError>;
    fn recv_frame(&mut self) -> Result<Option<MitCanFrame>, CoreError>;
}

/// Fixed-capacity in-memory FIFO loopback CAN bus for SIL tests without Linux SocketCAN.
#[derive(Clone, Debug)]
pub struct LoopbackCanBus<const N: usize> {
    buf: [MitCanFrame; N],
    head: usize,
    tail: usize,
    len: usize,
}

impl<const N: usize> Default for LoopbackCanBus<N> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const N: usize> LoopbackCanBus<N> {
    pub const fn new() -> Self {
        Self {
            buf: [MitCanFrame {
                can_id: 0,
                data: [0; 8],
            }; N],
            head: 0,
            tail: 0,
            len: 0,
        }
    }

    #[inline]
    pub const fn len(&self) -> usize {
        self.len
    }

    #[inline]
    pub const fn is_empty(&self) -> bool {
        self.len == 0
    }
}

impl<const N: usize> CanBus for LoopbackCanBus<N> {
    fn send_frame(&mut self, frame: &MitCanFrame) -> Result<(), CoreError> {
        if N == 0 || self.len >= N {
            return Err(CoreError::BufferFull);
        }
        if let Some(slot) = self.buf.get_mut(self.tail) {
            *slot = *frame;
        }
        self.tail = (self.tail + 1) % N;
        self.len = self.len.saturating_add(1);
        Ok(())
    }

    fn recv_frame(&mut self) -> Result<Option<MitCanFrame>, CoreError> {
        if self.len == 0 {
            return Ok(None);
        }
        let frame = self.buf.get(self.head).copied();
        self.head = (self.head + 1) % N;
        self.len = self.len.saturating_sub(1);
        Ok(frame)
    }
}

#[inline]
fn float_to_uint(val: f64, min: f64, max: f64, bits: u32) -> u16 {
    let span = max - min;
    if !val.is_finite() || !span.is_finite() || span <= 0.0 {
        return 0;
    }
    let clamped = val.clamp(min, max);
    let max_int = ((1u32 << bits) - 1) as f64;
    let scaled = ((clamped - min) * max_int / span) + 0.5;
    scaled.clamp(0.0, max_int) as u16
}

#[inline]
fn uint_to_float(raw: u16, min: f64, max: f64, bits: u32) -> f64 {
    let span = max - min;
    let max_int = ((1u32 << bits) - 1) as f64;
    (raw as f64) * span / max_int + min
}

/// Packs a `JointCommand` into the standard 8-byte MIT CAN payload.
pub fn pack_mit_command(can_id: u16, cmd: &JointCommand, limits: &MitCanLimits) -> MitCanFrame {
    let p_int = float_to_uint(cmd.target_position.as_f64(), limits.p_min, limits.p_max, 16);
    let v_int = float_to_uint(cmd.target_velocity.as_f64(), limits.v_min, limits.v_max, 12);
    let kp_int = float_to_uint(f64::from(cmd.kp), limits.kp_min, limits.kp_max, 12);
    let kd_int = float_to_uint(f64::from(cmd.kd), limits.kd_min, limits.kd_max, 12);
    let t_int = float_to_uint(
        cmd.feedforward_torque.as_f64(),
        limits.t_min,
        limits.t_max,
        12,
    );

    let data = [
        (p_int >> 8) as u8,
        (p_int & 0xFF) as u8,
        (v_int >> 4) as u8,
        (((v_int & 0x0F) << 4) | (kp_int >> 8)) as u8,
        (kp_int & 0xFF) as u8,
        (kd_int >> 4) as u8,
        (((kd_int & 0x0F) << 4) | (t_int >> 8)) as u8,
        (t_int & 0xFF) as u8,
    ];
    MitCanFrame { can_id, data }
}

/// Unpacks an 8-byte MIT CAN command frame back into a `JointCommand`.
pub fn unpack_mit_command(frame: &MitCanFrame, id: JointId, limits: &MitCanLimits) -> JointCommand {
    let d = &frame.data;
    let p_int = (u16::from(d[0]) << 8) | u16::from(d[1]);
    let v_int = (u16::from(d[2]) << 4) | (u16::from(d[3]) >> 4);
    let kp_int = (u16::from(d[3] & 0x0F) << 8) | u16::from(d[4]);
    let kd_int = (u16::from(d[5]) << 4) | (u16::from(d[6]) >> 4);
    let t_int = (u16::from(d[6] & 0x0F) << 8) | u16::from(d[7]);

    JointCommand {
        id,
        target_position: Radians::new(uint_to_float(p_int, limits.p_min, limits.p_max, 16)),
        target_velocity: RadiansPerSecond::new(uint_to_float(
            v_int,
            limits.v_min,
            limits.v_max,
            12,
        )),
        feedforward_torque: NewtonMeters::new(uint_to_float(t_int, limits.t_min, limits.t_max, 12)),
        kp: uint_to_float(kp_int, limits.kp_min, limits.kp_max, 12) as f32,
        kd: uint_to_float(kd_int, limits.kd_min, limits.kd_max, 12) as f32,
    }
}

/// Packs a `JointState` feedback reply into an 8-byte MIT CAN payload.
pub fn pack_mit_feedback(can_id: u16, state: &JointState, limits: &MitCanLimits) -> MitCanFrame {
    let motor_idx = state.id.motor_index();
    let p_int = float_to_uint(state.position.as_f64(), limits.p_min, limits.p_max, 16);
    let v_int = float_to_uint(state.velocity.as_f64(), limits.v_min, limits.v_max, 12);
    let t_int = float_to_uint(state.torque.as_f64(), limits.t_min, limits.t_max, 12);
    let temp_u8 = state.temperature_c.clamp(0.0, 255.0) as u8;

    let data = [
        motor_idx,
        (p_int >> 8) as u8,
        (p_int & 0xFF) as u8,
        (v_int >> 4) as u8,
        (((v_int & 0x0F) << 4) | (t_int >> 8)) as u8,
        (t_int & 0xFF) as u8,
        temp_u8,
        0,
    ];
    MitCanFrame { can_id, data }
}

/// Unpacks an MIT CAN feedback reply into a `JointState`.
pub fn unpack_mit_feedback(
    frame: &MitCanFrame,
    limits: &MitCanLimits,
) -> Result<JointState, CoreError> {
    let d = &frame.data;
    let id = JointId::from_motor_index(d[0]).ok_or(CoreError::OutOfRange)?;
    let p_int = (u16::from(d[1]) << 8) | u16::from(d[2]);
    let v_int = (u16::from(d[3]) << 4) | (u16::from(d[4]) >> 4);
    let t_int = (u16::from(d[4] & 0x0F) << 8) | u16::from(d[5]);

    Ok(JointState {
        id,
        position: Radians::new(uint_to_float(p_int, limits.p_min, limits.p_max, 16)),
        velocity: RadiansPerSecond::new(uint_to_float(v_int, limits.v_min, limits.v_max, 12)),
        torque: NewtonMeters::new(uint_to_float(t_int, limits.t_min, limits.t_max, 12)),
        temperature_c: f32::from(d[6]),
    })
}

/// Connection lifecycle state for Linux SocketCAN links.
#[derive(Copy, Clone, Debug, Default, Eq, PartialEq, Hash, Serialize, Deserialize)]
pub enum CanLinkState {
    #[default]
    Disconnected,
    Connecting,
    Ready,
    Faulted,
}

/// Timing and reconnect parameters for a SocketCAN driver state machine.
#[derive(Copy, Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SocketCanConfig {
    pub rx_timeout_ms: u64,
    pub reconnect_backoff_ms: u64,
    pub max_consecutive_errors: u32,
}

impl Default for SocketCanConfig {
    fn default() -> Self {
        Self {
            rx_timeout_ms: 50,
            reconnect_backoff_ms: 250,
            max_consecutive_errors: 3,
        }
    }
}

/// Platform-independent SocketCAN link supervisor state machine.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SocketCanDriver {
    config: SocketCanConfig,
    limits: MitCanLimits,
    state: CanLinkState,
    last_rx: Option<TimestampNs>,
    last_reconnect_attempt: Option<TimestampNs>,
    consecutive_errors: u32,
    pub tx_frames: u64,
    pub rx_frames: u64,
}

impl SocketCanDriver {
    pub const fn new(config: SocketCanConfig, limits: MitCanLimits) -> Self {
        Self {
            config,
            limits,
            state: CanLinkState::Disconnected,
            last_rx: None,
            last_reconnect_attempt: None,
            consecutive_errors: 0,
            tx_frames: 0,
            rx_frames: 0,
        }
    }

    #[inline]
    pub const fn state(&self) -> CanLinkState {
        self.state
    }

    #[inline]
    pub const fn limits(&self) -> &MitCanLimits {
        &self.limits
    }

    /// Marks the link as attempting connection.
    pub fn begin_connect(&mut self, now: TimestampNs) {
        self.state = CanLinkState::Connecting;
        self.last_reconnect_attempt = Some(now);
    }

    /// Marks the link ready after opening the SocketCAN interface.
    pub fn on_connected(&mut self, now: TimestampNs) {
        self.state = CanLinkState::Ready;
        self.last_rx = Some(now);
        self.consecutive_errors = 0;
    }

    /// Records a received CAN frame and resets error counters.
    pub fn on_rx_frame(&mut self, now: TimestampNs) {
        self.last_rx = Some(now);
        self.rx_frames = self.rx_frames.saturating_add(1);
        self.consecutive_errors = 0;
        self.state = CanLinkState::Ready;
    }

    /// Records a transmit/bus error and trips `Faulted` after threshold.
    pub fn on_bus_error(&mut self, now: TimestampNs) {
        self.consecutive_errors = self.consecutive_errors.saturating_add(1);
        if self.consecutive_errors >= self.config.max_consecutive_errors {
            self.state = CanLinkState::Faulted;
            self.last_reconnect_attempt = Some(now);
        }
    }

    /// Checks RX timeouts and reconnect backoff eligibility.
    pub fn poll(&mut self, now: TimestampNs) -> CanLinkState {
        match self.state {
            CanLinkState::Ready => {
                if let Some(last) = self.last_rx
                    && last.elapsed_ms(now) > self.config.rx_timeout_ms
                {
                    self.state = CanLinkState::Faulted;
                    self.last_reconnect_attempt = Some(now);
                }
            }
            CanLinkState::Faulted | CanLinkState::Disconnected => {
                let due = match self.last_reconnect_attempt {
                    Some(prev) => prev.elapsed_ms(now) >= self.config.reconnect_backoff_ms,
                    None => true,
                };
                if due {
                    self.state = CanLinkState::Connecting;
                    self.last_reconnect_attempt = Some(now);
                }
            }
            CanLinkState::Connecting => {}
        }
        self.state
    }

    /// Prepares an encoded MIT command frame if the link is ready.
    pub fn encode_command(&mut self, cmd: &JointCommand) -> Result<MitCanFrame, CoreError> {
        if self.state != CanLinkState::Ready {
            return Err(CoreError::NotReady);
        }
        self.tx_frames = self.tx_frames.saturating_add(1);
        let can_id = u16::from(cmd.id.motor_index()).saturating_add(1);
        Ok(pack_mit_command(can_id, cmd, &self.limits))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use rustrbo_core::locomotion::{JointRole, LegId};

    #[test]
    fn mit_command_pack_unpack_roundtrip() {
        let limits = MitCanLimits::default();
        let id = JointId::new(LegId::FrontLeft, JointRole::Calf);
        let cmd = JointCommand {
            id,
            target_position: Radians::new(-1.35),
            target_velocity: RadiansPerSecond::new(4.2),
            feedforward_torque: NewtonMeters::new(8.5),
            kp: 35.0,
            kd: 1.25,
        };
        let frame = pack_mit_command(3, &cmd, &limits);
        let back = unpack_mit_command(&frame, id, &limits);
        assert_eq!(back.id, id);
        assert!((back.target_position.as_f64() - cmd.target_position.as_f64()).abs() < 1e-3);
        assert!((back.target_velocity.as_f64() - cmd.target_velocity.as_f64()).abs() < 0.03);
        assert!((back.feedforward_torque.as_f64() - cmd.feedforward_torque.as_f64()).abs() < 0.02);
        assert!((back.kp - cmd.kp).abs() < 0.2);
        assert!((back.kd - cmd.kd).abs() < 0.01);
    }

    #[test]
    fn mit_feedback_roundtrip_and_invalid_motor_index() {
        let limits = MitCanLimits::default();
        let id = JointId::new(LegId::RearRight, JointRole::Thigh);
        let state = JointState {
            id,
            position: Radians::new(0.85),
            velocity: RadiansPerSecond::new(-2.5),
            torque: NewtonMeters::new(-5.0),
            temperature_c: 47.0,
        };
        let frame = pack_mit_feedback(11, &state, &limits);
        let back = unpack_mit_feedback(&frame, &limits).expect("valid feedback");
        assert_eq!(back.id, id);
        assert!((back.position.as_f64() - state.position.as_f64()).abs() < 1e-3);
        assert!((back.velocity.as_f64() - state.velocity.as_f64()).abs() < 0.03);
        assert!((back.torque.as_f64() - state.torque.as_f64()).abs() < 0.02);
        assert_eq!(back.temperature_c, 47.0);

        let bad = MitCanFrame {
            can_id: 99,
            data: [99, 0, 0, 0, 0, 0, 0, 0],
        };
        assert_eq!(
            unpack_mit_feedback(&bad, &limits),
            Err(CoreError::OutOfRange)
        );
    }

    #[test]
    fn socketcan_state_machine_handles_timeout_and_reconnect() {
        let mut drv = SocketCanDriver::new(SocketCanConfig::default(), MitCanLimits::default());
        let id = JointId::new(LegId::FrontLeft, JointRole::HipAbduction);
        assert_eq!(
            drv.encode_command(&JointCommand::zero_torque(id)),
            Err(CoreError::NotReady)
        );
        drv.on_connected(TimestampNs::from_millis(0));
        assert!(drv.encode_command(&JointCommand::zero_torque(id)).is_ok());

        // Timeout beyond 50ms transitions to Faulted.
        assert_eq!(
            drv.poll(TimestampNs::from_millis(100)),
            CanLinkState::Faulted
        );
        // Backoff elapsed (>= 250ms) transitions to Connecting.
        assert_eq!(
            drv.poll(TimestampNs::from_millis(360)),
            CanLinkState::Connecting
        );
        drv.on_rx_frame(TimestampNs::from_millis(370));
        assert_eq!(drv.state(), CanLinkState::Ready);
        assert_eq!(drv.rx_frames, 1);
    }

    #[test]
    fn loopback_can_bus_fifo_and_overflow() {
        let mut bus: LoopbackCanBus<4> = LoopbackCanBus::new();
        assert!(bus.is_empty());
        assert_eq!(bus.recv_frame(), Ok(None));

        for id in 1u16..=4 {
            let f = MitCanFrame {
                can_id: id,
                data: [id as u8; 8],
            };
            assert_eq!(bus.send_frame(&f), Ok(()));
        }
        assert_eq!(bus.len(), 4);
        assert_eq!(
            bus.send_frame(&MitCanFrame {
                can_id: 5,
                data: [5; 8],
            }),
            Err(CoreError::BufferFull)
        );
        for id in 1u16..=4 {
            let got = bus.recv_frame().expect("ok").expect("frame");
            assert_eq!(got.can_id, id);
        }
        assert!(bus.is_empty());
    }
}
