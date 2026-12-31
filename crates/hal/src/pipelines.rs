//! `#![no_std]` zero-alloc hardware transport pipelines for **RustRbo**.
//!
//! Provides a [`SerialPort`] abstraction, [`LoopbackSerialPort`], resynchronizing
//! serial streaming pipelines for LD19 LiDAR and WT901 IMU sensors, a 12-DOF MIT
//! CAN quadruped controller, and a framed UART differential-drive controller.

use crate::can_mit::{
    CanBus, MIT_DISABLE_MOTOR, MIT_ENABLE_MOTOR, MIT_ZERO_POSITION, MitCanFrame, MitCanLimits,
    pack_mit_command, unpack_mit_feedback,
};
use crate::imu_codec::{
    WT901_HEADER, WT901_PACKET_LEN, WT901_TYPE_ACCEL, WT901_TYPE_ANGLE, WT901_TYPE_GYRO,
    Wt901Assembler,
};
use crate::lidar_codec::{
    LD19_HEADER, LD19_PACKET_LEN, LD19_VER_LEN, Ld19ScanAssembler, parse_ld19_packet,
};
use crate::uart::{MAX_UART_WIRE_LEN, UartConfig, UartDriver, UartFrame};
use rustrbo_core::locomotion::{
    FootContact, JointId, JointRole, JointState, LegId, NUM_QUADRUPED_JOINTS, QuadrupedCommand,
    QuadrupedState, WheelCommand,
};
use rustrbo_core::sensors::{ImuSample, LaserScan};
use rustrbo_core::traits::{Actuator, CoreError};
use rustrbo_core::units::TimestampNs;

/// Hardware-independent byte-stream serial transport for `#![no_std]` sensor/MCU pipelines.
pub trait SerialPort {
    fn read_bytes(&mut self, dst: &mut [u8]) -> Result<usize, CoreError>;
    fn write_bytes(&mut self, src: &[u8]) -> Result<usize, CoreError>;
}

/// Fixed-capacity in-memory FIFO loopback serial port for SIL tests without hardware TTYs.
#[derive(Clone, Debug)]
pub struct LoopbackSerialPort<const N: usize> {
    buf: [u8; N],
    head: usize,
    tail: usize,
    len: usize,
}

impl<const N: usize> Default for LoopbackSerialPort<N> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const N: usize> LoopbackSerialPort<N> {
    pub const fn new() -> Self {
        Self {
            buf: [0u8; N],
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

    pub fn clear(&mut self) {
        self.head = 0;
        self.tail = 0;
        self.len = 0;
    }
}

impl<const N: usize> SerialPort for LoopbackSerialPort<N> {
    fn read_bytes(&mut self, dst: &mut [u8]) -> Result<usize, CoreError> {
        if N == 0 {
            return Ok(0);
        }
        let count = dst.len().min(self.len);
        for i in 0..count {
            if let (Some(out), Some(&b)) = (dst.get_mut(i), self.buf.get(self.head)) {
                *out = b;
            }
            self.head = (self.head + 1) % N;
            self.len = self.len.saturating_sub(1);
        }
        Ok(count)
    }

    fn write_bytes(&mut self, src: &[u8]) -> Result<usize, CoreError> {
        if N == 0 || src.len() > N.saturating_sub(self.len) {
            return Err(CoreError::BufferFull);
        }
        for &b in src {
            if let Some(slot) = self.buf.get_mut(self.tail) {
                *slot = b;
            }
            self.tail = (self.tail + 1) % N;
            self.len = self.len.saturating_add(1);
        }
        Ok(src.len())
    }
}

fn shift_buffer_left<const N: usize>(buf: &mut [u8; N], buf_len: &mut usize, drop_count: usize) {
    let n = drop_count.min(*buf_len);
    if n == 0 {
        return;
    }
    let remaining = buf_len.saturating_sub(n);
    if remaining > 0 {
        buf.copy_within(n..*buf_len, 0);
    }
    *buf_len = remaining;
}

/// Streaming byte-resynchronizing pipeline converting LD19 serial bytes into 360° `LaserScan`s.
#[derive(Clone, Debug)]
pub struct Ld19SerialPipeline<P: SerialPort> {
    port: P,
    assembler: Ld19ScanAssembler,
    buf: [u8; 128],
    buf_len: usize,
    pub valid_packets: u64,
    pub crc_errors: u64,
    pub dropped_bytes: u64,
}

impl<P: SerialPort> Ld19SerialPipeline<P> {
    pub const fn new(port: P, assembler: Ld19ScanAssembler) -> Self {
        Self {
            port,
            assembler,
            buf: [0u8; 128],
            buf_len: 0,
            valid_packets: 0,
            crc_errors: 0,
            dropped_bytes: 0,
        }
    }

    #[inline]
    pub const fn port(&self) -> &P {
        &self.port
    }

    #[inline]
    pub fn port_mut(&mut self) -> &mut P {
        &mut self.port
    }

    /// Reads available serial bytes, resyncs on `[0x54, 0x2C]`, and emits the latest complete scan.
    pub fn poll(&mut self, now: TimestampNs) -> Result<Option<LaserScan>, CoreError> {
        let mut latest_scan = None;
        loop {
            let mut read_any = false;
            if let Some(tail) = self.buf.get_mut(self.buf_len..)
                && !tail.is_empty()
            {
                let n = self.port.read_bytes(tail)?;
                if n > 0 {
                    self.buf_len = self.buf_len.saturating_add(n);
                    read_any = true;
                }
            }

            let mut progressed = false;
            loop {
                if self.buf_len < 2 {
                    break;
                }
                let sync_idx = (0..self.buf_len.saturating_sub(1)).find(|&i| {
                    self.buf.get(i).copied() == Some(LD19_HEADER)
                        && self.buf.get(i + 1).copied() == Some(LD19_VER_LEN)
                });
                let Some(idx) = sync_idx else {
                    // Keep last byte in case it is a split `LD19_HEADER`.
                    let drop_n = if self.buf.get(self.buf_len.saturating_sub(1)).copied()
                        == Some(LD19_HEADER)
                    {
                        self.buf_len.saturating_sub(1)
                    } else {
                        self.buf_len
                    };
                    if drop_n > 0 {
                        self.dropped_bytes = self.dropped_bytes.saturating_add(drop_n as u64);
                        shift_buffer_left(&mut self.buf, &mut self.buf_len, drop_n);
                        progressed = true;
                    }
                    break;
                };

                if idx > 0 {
                    self.dropped_bytes = self.dropped_bytes.saturating_add(idx as u64);
                    shift_buffer_left(&mut self.buf, &mut self.buf_len, idx);
                    progressed = true;
                }

                if self.buf_len < LD19_PACKET_LEN {
                    break;
                }

                let mut frame = [0u8; LD19_PACKET_LEN];
                if let Some(src) = self.buf.get(..LD19_PACKET_LEN) {
                    frame.copy_from_slice(src);
                }
                match parse_ld19_packet(&frame) {
                    Ok(pkt) => {
                        self.valid_packets = self.valid_packets.saturating_add(1);
                        shift_buffer_left(&mut self.buf, &mut self.buf_len, LD19_PACKET_LEN);
                        if let Some(scan) = self.assembler.push_packet(&pkt, now) {
                            latest_scan = Some(scan);
                        }
                        progressed = true;
                    }
                    Err(_) => {
                        self.crc_errors = self.crc_errors.saturating_add(1);
                        self.dropped_bytes = self.dropped_bytes.saturating_add(1);
                        shift_buffer_left(&mut self.buf, &mut self.buf_len, 1);
                        progressed = true;
                    }
                }
            }

            if !read_any && !progressed {
                break;
            }
        }
        Ok(latest_scan)
    }
}

#[inline]
const fn is_wt901_type(byte: u8) -> bool {
    matches!(byte, WT901_TYPE_ACCEL | WT901_TYPE_GYRO | WT901_TYPE_ANGLE)
}

/// Streaming byte-resynchronizing pipeline converting WT901 serial bytes into `ImuSample`s.
#[derive(Clone, Debug)]
pub struct Wt901SerialPipeline<P: SerialPort> {
    port: P,
    assembler: Wt901Assembler,
    buf: [u8; 64],
    buf_len: usize,
    pub valid_packets: u64,
    pub checksum_errors: u64,
    pub dropped_bytes: u64,
}

impl<P: SerialPort> Wt901SerialPipeline<P> {
    pub const fn new(port: P) -> Self {
        Self {
            port,
            assembler: Wt901Assembler::new(),
            buf: [0u8; 64],
            buf_len: 0,
            valid_packets: 0,
            checksum_errors: 0,
            dropped_bytes: 0,
        }
    }

    #[inline]
    pub const fn port(&self) -> &P {
        &self.port
    }

    #[inline]
    pub fn port_mut(&mut self) -> &mut P {
        &mut self.port
    }

    /// Reads available serial bytes, resyncs on `0x55` + packet type, and emits fused `ImuSample`s.
    pub fn poll(&mut self, now: TimestampNs) -> Result<Option<ImuSample>, CoreError> {
        let mut latest_sample = None;
        loop {
            let mut read_any = false;
            if let Some(tail) = self.buf.get_mut(self.buf_len..)
                && !tail.is_empty()
            {
                let n = self.port.read_bytes(tail)?;
                if n > 0 {
                    self.buf_len = self.buf_len.saturating_add(n);
                    read_any = true;
                }
            }

            let mut progressed = false;
            loop {
                if self.buf_len < 2 {
                    break;
                }
                let sync_idx = (0..self.buf_len.saturating_sub(1)).find(|&i| {
                    self.buf.get(i).copied() == Some(WT901_HEADER)
                        && self.buf.get(i + 1).copied().is_some_and(is_wt901_type)
                });
                let Some(idx) = sync_idx else {
                    let drop_n = if self.buf.get(self.buf_len.saturating_sub(1)).copied()
                        == Some(WT901_HEADER)
                    {
                        self.buf_len.saturating_sub(1)
                    } else {
                        self.buf_len
                    };
                    if drop_n > 0 {
                        self.dropped_bytes = self.dropped_bytes.saturating_add(drop_n as u64);
                        shift_buffer_left(&mut self.buf, &mut self.buf_len, drop_n);
                        progressed = true;
                    }
                    break;
                };

                if idx > 0 {
                    self.dropped_bytes = self.dropped_bytes.saturating_add(idx as u64);
                    shift_buffer_left(&mut self.buf, &mut self.buf_len, idx);
                    progressed = true;
                }

                if self.buf_len < WT901_PACKET_LEN {
                    break;
                }

                let mut frame = [0u8; WT901_PACKET_LEN];
                if let Some(src) = self.buf.get(..WT901_PACKET_LEN) {
                    frame.copy_from_slice(src);
                }
                match self.assembler.feed_packet(&frame, now) {
                    Ok(maybe_sample) => {
                        self.valid_packets = self.valid_packets.saturating_add(1);
                        shift_buffer_left(&mut self.buf, &mut self.buf_len, WT901_PACKET_LEN);
                        if let Some(sample) = maybe_sample {
                            latest_sample = Some(sample);
                        }
                        progressed = true;
                    }
                    Err(_) => {
                        self.checksum_errors = self.checksum_errors.saturating_add(1);
                        self.dropped_bytes = self.dropped_bytes.saturating_add(1);
                        shift_buffer_left(&mut self.buf, &mut self.buf_len, 1);
                        progressed = true;
                    }
                }
            }

            if !read_any && !progressed {
                break;
            }
        }
        Ok(latest_sample)
    }
}

/// 12-DOF MIT/FOC BLDC actuator controller operating over any [`CanBus`].
#[derive(Clone, Debug)]
pub struct QuadrupedCanBusController<B: CanBus> {
    bus: B,
    limits: MitCanLimits,
    base_can_id: u16,
    state: QuadrupedState,
    enabled: bool,
}

impl<B: CanBus> QuadrupedCanBusController<B> {
    pub fn new(bus: B, limits: MitCanLimits, base_can_id: u16) -> Self {
        let mut joints =
            [JointState::zeroed(JointId::new(LegId::FrontLeft, JointRole::HipAbduction));
                NUM_QUADRUPED_JOINTS];
        for (i, slot) in joints.iter_mut().enumerate() {
            if let Some(id) = JointId::from_motor_index(i as u8) {
                *slot = JointState::zeroed(id);
            }
        }
        let contacts = [
            FootContact {
                leg: LegId::FrontLeft,
                in_contact: false,
                normal_force_n: 0.0,
            },
            FootContact {
                leg: LegId::FrontRight,
                in_contact: false,
                normal_force_n: 0.0,
            },
            FootContact {
                leg: LegId::RearLeft,
                in_contact: false,
                normal_force_n: 0.0,
            },
            FootContact {
                leg: LegId::RearRight,
                in_contact: false,
                normal_force_n: 0.0,
            },
        ];
        Self {
            bus,
            limits,
            base_can_id,
            state: QuadrupedState {
                timestamp: TimestampNs::ZERO,
                joints,
                contacts,
            },
            enabled: false,
        }
    }

    /// Sends MIT enable commands (`0xFC`) to all 12 actuators.
    pub fn enable_all(&mut self) -> Result<(), CoreError> {
        for idx in 0..NUM_QUADRUPED_JOINTS {
            let frame = MitCanFrame {
                can_id: self.base_can_id.saturating_add(idx as u16),
                data: MIT_ENABLE_MOTOR,
            };
            self.bus.send_frame(&frame)?;
        }
        self.enabled = true;
        Ok(())
    }

    /// Sends MIT zero-position commands (`0xFE`) to all 12 actuators.
    pub fn zero_all(&mut self) -> Result<(), CoreError> {
        for idx in 0..NUM_QUADRUPED_JOINTS {
            let frame = MitCanFrame {
                can_id: self.base_can_id.saturating_add(idx as u16),
                data: MIT_ZERO_POSITION,
            };
            self.bus.send_frame(&frame)?;
        }
        Ok(())
    }

    /// Drains pending CAN feedback frames and updates the cached 12-DOF `QuadrupedState`.
    pub fn poll_feedback(&mut self, now: TimestampNs) -> Result<usize, CoreError> {
        let mut count = 0usize;
        while let Some(frame) = self.bus.recv_frame()? {
            if let Ok(joint) = unpack_mit_feedback(&frame, &self.limits)
                && let Some(slot) = self.state.joints.get_mut(joint.id.motor_index() as usize)
            {
                *slot = joint;
                self.state.timestamp = now;
                count = count.saturating_add(1);
            }
        }
        Ok(count)
    }

    #[inline]
    pub const fn state(&self) -> &QuadrupedState {
        &self.state
    }

    #[inline]
    pub const fn is_enabled(&self) -> bool {
        self.enabled
    }

    #[inline]
    pub const fn bus(&self) -> &B {
        &self.bus
    }

    #[inline]
    pub fn bus_mut(&mut self) -> &mut B {
        &mut self.bus
    }
}

impl<B: CanBus> Actuator for QuadrupedCanBusController<B> {
    type Command = QuadrupedCommand;

    fn apply(&mut self, cmd: &Self::Command) -> Result<(), CoreError> {
        if !self.enabled {
            return Err(CoreError::NotReady);
        }
        for joint_cmd in &cmd.joints {
            let can_id = self
                .base_can_id
                .saturating_add(u16::from(joint_cmd.id.motor_index()));
            let frame = pack_mit_command(can_id, joint_cmd, &self.limits);
            self.bus.send_frame(&frame)?;
        }
        Ok(())
    }

    fn emergency_stop(&mut self) -> Result<(), CoreError> {
        for idx in 0..NUM_QUADRUPED_JOINTS {
            let frame = MitCanFrame {
                can_id: self.base_can_id.saturating_add(idx as u16),
                data: MIT_DISABLE_MOTOR,
            };
            self.bus.send_frame(&frame)?;
        }
        self.enabled = false;
        Ok(())
    }
}

/// Framed UART differential-drive actuator controller operating over any [`SerialPort`].
#[derive(Clone, Debug)]
pub struct DiffDriveUartController<P: SerialPort> {
    port: P,
    driver: UartDriver,
    last_cmd: WheelCommand,
    stopped: bool,
}

impl<P: SerialPort> DiffDriveUartController<P> {
    pub const fn new(port: P, config: UartConfig) -> Self {
        Self {
            port,
            driver: UartDriver::new(config),
            last_cmd: WheelCommand::stop(TimestampNs::ZERO),
            stopped: false,
        }
    }

    #[inline]
    pub const fn port(&self) -> &P {
        &self.port
    }

    #[inline]
    pub fn port_mut(&mut self) -> &mut P {
        &mut self.port
    }

    #[inline]
    pub const fn driver(&self) -> &UartDriver {
        &self.driver
    }

    #[inline]
    pub const fn last_command(&self) -> WheelCommand {
        self.last_cmd
    }

    pub fn clear_emergency_stop(&mut self) {
        self.stopped = false;
    }

    fn write_wheel_frame(&mut self, cmd: &WheelCommand) -> Result<(), CoreError> {
        let frame = UartFrame::encode_wheel_command(cmd)?;
        let mut wire = [0u8; MAX_UART_WIRE_LEN];
        let written = frame.to_wire_bytes(&mut wire)?;
        let slice = wire.get(..written).ok_or(CoreError::BufferFull)?;
        let _ = self.port.write_bytes(slice)?;
        self.driver.tx_count = self.driver.tx_count.saturating_add(1);
        Ok(())
    }
}

impl<P: SerialPort> Actuator for DiffDriveUartController<P> {
    type Command = WheelCommand;

    fn apply(&mut self, cmd: &Self::Command) -> Result<(), CoreError> {
        if self.stopped {
            return Err(CoreError::NotReady);
        }
        if !cmd.left_vel.is_finite() || !cmd.right_vel.is_finite() {
            return Err(CoreError::InvalidInput);
        }
        self.write_wheel_frame(cmd)?;
        self.last_cmd = *cmd;
        Ok(())
    }

    fn emergency_stop(&mut self) -> Result<(), CoreError> {
        self.stopped = true;
        let stop_cmd = WheelCommand::stop(TimestampNs::ZERO);
        self.write_wheel_frame(&stop_cmd)?;
        self.last_cmd = stop_cmd;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::can_mit::{LoopbackCanBus, pack_mit_feedback, unpack_mit_command};
    use crate::imu_codec::{Wt901Packet, encode_wt901_packet};
    use crate::lidar_codec::{LD19_POINTS_PER_PACKET, Ld19Packet, Ld19Point, encode_ld19_packet};
    use rustrbo_core::geometry::{OrientationRpy, Vec3};
    use rustrbo_core::units::{Meters, MetersPerSecond, NewtonMeters, Radians, RadiansPerSecond};

    #[test]
    fn loopback_serial_port_fifo_and_buffer_full() {
        let mut port = LoopbackSerialPort::<8>::new();
        assert!(port.is_empty());
        assert_eq!(port.write_bytes(b"hello").expect("write"), 5);
        assert_eq!(port.len(), 5);
        assert_eq!(port.write_bytes(b"1234"), Err(CoreError::BufferFull));

        let mut out = [0u8; 3];
        assert_eq!(port.read_bytes(&mut out).expect("read 1"), 3);
        assert_eq!(&out, b"hel");
        assert_eq!(port.write_bytes(b"world").expect("wrap write"), 5);

        let mut rest = [0u8; 8];
        assert_eq!(port.read_bytes(&mut rest).expect("read 2"), 7);
        assert_eq!(&rest[..7], b"loworld");
        assert!(port.is_empty());
    }

    #[test]
    fn ld19_serial_pipeline_resyncs_through_garbage_and_emits_360_scan() {
        let mut port = LoopbackSerialPort::<256>::new();
        let pkt1 = Ld19Packet {
            speed_dps: 3600,
            start_angle_cdeg: 0,
            end_angle_cdeg: 1100,
            timestamp_ms: 10,
            points: [Ld19Point {
                distance_mm: 1500,
                intensity: 200,
            }; LD19_POINTS_PER_PACKET],
        };
        let pkt2 = Ld19Packet {
            speed_dps: 3600,
            start_angle_cdeg: 200, // wraps backward -> flushes scan
            end_angle_cdeg: 1300,
            timestamp_ms: 20,
            points: [Ld19Point {
                distance_mm: 2000,
                intensity: 200,
            }; LD19_POINTS_PER_PACKET],
        };

        let raw1 = encode_ld19_packet(&pkt1);
        let mut bad_crc = raw1;
        bad_crc[LD19_PACKET_LEN - 1] ^= 0xFF;
        let raw2 = encode_ld19_packet(&pkt2);

        port.write_bytes(&[0x01, 0x02, LD19_HEADER, 0x99])
            .expect("garbage");
        port.write_bytes(&bad_crc).expect("bad crc packet");
        port.write_bytes(&raw1).expect("pkt1");
        port.write_bytes(&raw2).expect("pkt2");

        let assembler = Ld19ScanAssembler::new(50, Meters::new(0.1), Meters::new(12.0));
        let mut pipeline = Ld19SerialPipeline::new(port, assembler);
        let scan = pipeline
            .poll(TimestampNs::from_millis(100))
            .expect("poll")
            .expect("complete 360 scan");

        assert_eq!(pipeline.valid_packets, 2);
        assert_eq!(pipeline.crc_errors, 1);
        assert!(pipeline.dropped_bytes >= 5);
        assert_eq!(scan.len(), 360);
        assert!((scan.ranges()[0] - 1.5).abs() < 1e-3);
    }

    #[test]
    fn wt901_serial_pipeline_resyncs_and_fuses_imu_sample() {
        let mut port = LoopbackSerialPort::<128>::new();
        let a = encode_wt901_packet(&Wt901Packet::Accel(Vec3::new(0.0, 0.0, 9.81)));
        let g = encode_wt901_packet(&Wt901Packet::Gyro(Vec3::new(0.1, -0.2, 0.3)));
        let o = encode_wt901_packet(&Wt901Packet::Orientation(OrientationRpy::new(
            Radians::new(0.05),
            Radians::new(-0.08),
            Radians::new(1.0),
        )));
        let mut bad_a = a;
        bad_a[WT901_PACKET_LEN - 1] = bad_a[WT901_PACKET_LEN - 1].wrapping_add(1);

        port.write_bytes(&[0xFF, 0x55, 0x00]).expect("garbage");
        port.write_bytes(&bad_a).expect("bad checksum");
        port.write_bytes(&a).expect("accel");
        port.write_bytes(&g).expect("gyro");
        port.write_bytes(&o).expect("angle");

        let mut pipeline = Wt901SerialPipeline::new(port);
        let sample = pipeline
            .poll(TimestampNs::from_millis(50))
            .expect("poll")
            .expect("fused imu");

        assert_eq!(pipeline.valid_packets, 3);
        assert_eq!(pipeline.checksum_errors, 1);
        assert!(pipeline.dropped_bytes >= 4);
        assert!((sample.accel.z - 9.81).abs() < 0.05);
        assert!((sample.gyro.z - 0.3).abs() < 0.01);
        assert!((sample.orientation.yaw.as_f64() - 1.0).abs() < 0.01);
    }

    #[test]
    fn quadruped_can_controller_applies_12_joints_polls_feedback_and_estops() {
        let bus = LoopbackCanBus::<32>::new();
        let limits = MitCanLimits::default();
        let mut ctrl = QuadrupedCanBusController::new(bus, limits, 0x10);
        let cmd = QuadrupedCommand::zero_torque(TimestampNs::from_millis(10));

        assert!(!ctrl.is_enabled());
        assert_eq!(ctrl.apply(&cmd), Err(CoreError::NotReady));

        ctrl.enable_all().expect("enable");
        assert!(ctrl.is_enabled());
        for i in 0..NUM_QUADRUPED_JOINTS {
            let f = ctrl
                .bus_mut()
                .recv_frame()
                .expect("recv")
                .expect("enable frame");
            assert_eq!(f.can_id, 0x10 + i as u16);
            assert_eq!(f.data, MIT_ENABLE_MOTOR);
        }

        let mut cmd2 = cmd;
        cmd2.joints[5].target_position = Radians::new(0.75);
        ctrl.apply(&cmd2).expect("apply 12 joints");
        for i in 0..NUM_QUADRUPED_JOINTS {
            let f = ctrl
                .bus_mut()
                .recv_frame()
                .expect("recv")
                .expect("cmd frame");
            assert_eq!(f.can_id, 0x10 + i as u16);
            if i == 5 {
                let decoded = unpack_mit_command(&f, cmd2.joints[5].id, &limits);
                assert!((decoded.target_position.as_f64() - 0.75).abs() < 0.01);
            }
        }

        // Inject joint feedback and poll back.
        let fb = JointState {
            id: JointId::from_motor_index(2).expect("id"),
            position: Radians::new(-0.4),
            velocity: RadiansPerSecond::new(1.2),
            torque: NewtonMeters::new(3.5),
            temperature_c: 42.0,
        };
        ctrl.bus_mut()
            .send_frame(&pack_mit_feedback(0x12, &fb, &limits))
            .expect("inject fb");
        assert_eq!(
            ctrl.poll_feedback(TimestampNs::from_millis(20))
                .expect("poll fb"),
            1
        );
        assert!((ctrl.state().joints[2].position.as_f64() + 0.4).abs() < 0.01);
        assert_eq!(ctrl.state().joints[2].temperature_c, 42.0);

        ctrl.emergency_stop().expect("estop");
        assert!(!ctrl.is_enabled());
        for i in 0..NUM_QUADRUPED_JOINTS {
            let f = ctrl
                .bus_mut()
                .recv_frame()
                .expect("recv")
                .expect("disable frame");
            assert_eq!(f.can_id, 0x10 + i as u16);
            assert_eq!(f.data, MIT_DISABLE_MOTOR);
        }
    }

    #[test]
    fn diffdrive_uart_controller_encodes_commands_and_estop_frame() {
        let port = LoopbackSerialPort::<128>::new();
        let mut ctrl = DiffDriveUartController::new(port, UartConfig::default());

        let bad = WheelCommand {
            timestamp: TimestampNs::from_millis(1),
            left_vel: MetersPerSecond::new(f64::NAN),
            right_vel: MetersPerSecond::new(0.0),
        };
        assert_eq!(ctrl.apply(&bad), Err(CoreError::InvalidInput));

        let cmd = WheelCommand {
            timestamp: TimestampNs::from_millis(10),
            left_vel: MetersPerSecond::new(0.5),
            right_vel: MetersPerSecond::new(-0.25),
        };
        ctrl.apply(&cmd).expect("apply");
        assert_eq!(ctrl.driver().tx_count, 1);

        let mut raw = [0u8; 64];
        let n = ctrl.port_mut().read_bytes(&mut raw).expect("read");
        let (frame, consumed) = UartFrame::from_wire_bytes(&raw[..n]).expect("parse");
        assert_eq!(consumed, n);
        assert_eq!(frame.msg_type, 0x10);
        let l = f32::from_le_bytes(frame.payload()[0..4].try_into().expect("4b"));
        let r = f32::from_le_bytes(frame.payload()[4..8].try_into().expect("4b"));
        assert!((l - 0.5).abs() < 1e-6);
        assert!((r + 0.25).abs() < 1e-6);

        ctrl.emergency_stop().expect("estop");
        assert_eq!(ctrl.apply(&cmd), Err(CoreError::NotReady));
        let n2 = ctrl.port_mut().read_bytes(&mut raw).expect("read stop");
        let (stop_frame, _) = UartFrame::from_wire_bytes(&raw[..n2]).expect("parse stop");
        assert_eq!(stop_frame.payload(), &[0u8; 8]);
    }
}
