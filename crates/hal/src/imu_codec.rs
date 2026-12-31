//! `#![no_std]` binary protocol decoder for WitMotion WT901 / JY901 9-axis IMUs.
//!
//! Frame layout (11 bytes):
//! - Byte 0: header `0x55`
//! - Byte 1: type (`0x51` accel ±16g, `0x52` gyro ±2000°/s, `0x53` RPY ±180°)
//! - Bytes 2..8: three `i16 LE` axes (`x/roll`, `y/pitch`, `z/yaw`)
//! - Bytes 8..10: reserved/temperature (`i16 LE`)
//! - Byte 10: wrapping 8-bit sum of bytes `0..10`

use core::f64::consts::PI;

use rustrbo_core::geometry::{OrientationRpy, Vec3};
use rustrbo_core::sensors::ImuSample;
use rustrbo_core::traits::CoreError;
use rustrbo_core::units::{Radians, TimestampNs};
use serde::{Deserialize, Serialize};

pub const WT901_HEADER: u8 = 0x55;
pub const WT901_PACKET_LEN: usize = 11;
pub const WT901_TYPE_ACCEL: u8 = 0x51;
pub const WT901_TYPE_GYRO: u8 = 0x52;
pub const WT901_TYPE_ANGLE: u8 = 0x53;

const GRAVITY_MPS2: f64 = 9.806_65;
const ACCEL_SCALE: f64 = (16.0 * GRAVITY_MPS2) / 32_768.0;
const GYRO_SCALE: f64 = (2_000.0 * PI / 180.0) / 32_768.0;
const ANGLE_SCALE: f64 = PI / 32_768.0;

/// Decoded WitMotion WT901 packet in SI units.
#[derive(Copy, Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum Wt901Packet {
    Accel(Vec3),
    Gyro(Vec3),
    Orientation(OrientationRpy),
}

/// Computes the WT901 wrapping 8-bit additive checksum.
pub fn wt901_checksum(bytes: &[u8]) -> u8 {
    let mut sum = 0u8;
    for &b in bytes {
        sum = sum.wrapping_add(b);
    }
    sum
}

#[inline]
fn read_i16_le(buf: &[u8], offset: usize) -> Result<i16, CoreError> {
    let lo = *buf.get(offset).ok_or(CoreError::InvalidInput)?;
    let hi = *buf.get(offset + 1).ok_or(CoreError::InvalidInput)?;
    Ok(i16::from_le_bytes([lo, hi]))
}

#[inline]
fn write_i16_le(buf: &mut [u8], offset: usize, value: f64, scale: f64) {
    let raw = (value / scale).clamp(f64::from(i16::MIN), f64::from(i16::MAX)) as i16;
    let [lo, hi] = raw.to_le_bytes();
    if let Some(dst) = buf.get_mut(offset) {
        *dst = lo;
    }
    if let Some(dst) = buf.get_mut(offset + 1) {
        *dst = hi;
    }
}

/// Parses and validates an 11-byte WT901 IMU binary packet into SI units.
pub fn parse_wt901_packet(raw: &[u8; WT901_PACKET_LEN]) -> Result<Wt901Packet, CoreError> {
    if raw.first().copied() != Some(WT901_HEADER) {
        return Err(CoreError::InvalidInput);
    }
    let body = raw
        .get(..WT901_PACKET_LEN - 1)
        .ok_or(CoreError::InvalidInput)?;
    let expected = *raw
        .get(WT901_PACKET_LEN - 1)
        .ok_or(CoreError::InvalidInput)?;
    if wt901_checksum(body) != expected {
        return Err(CoreError::InvalidInput);
    }

    let pkt_type = *raw.get(1).ok_or(CoreError::InvalidInput)?;
    let a = f64::from(read_i16_le(raw, 2)?);
    let b = f64::from(read_i16_le(raw, 4)?);
    let c = f64::from(read_i16_le(raw, 6)?);

    match pkt_type {
        WT901_TYPE_ACCEL => Ok(Wt901Packet::Accel(Vec3::new(
            a * ACCEL_SCALE,
            b * ACCEL_SCALE,
            c * ACCEL_SCALE,
        ))),
        WT901_TYPE_GYRO => Ok(Wt901Packet::Gyro(Vec3::new(
            a * GYRO_SCALE,
            b * GYRO_SCALE,
            c * GYRO_SCALE,
        ))),
        WT901_TYPE_ANGLE => Ok(Wt901Packet::Orientation(OrientationRpy::new(
            Radians::new(a * ANGLE_SCALE),
            Radians::new(b * ANGLE_SCALE),
            Radians::new(c * ANGLE_SCALE),
        ))),
        _ => Err(CoreError::InvalidInput),
    }
}

/// Encodes a `Wt901Packet` in SI units into its 11-byte wire frame.
pub fn encode_wt901_packet(pkt: &Wt901Packet) -> [u8; WT901_PACKET_LEN] {
    let mut buf = [0u8; WT901_PACKET_LEN];
    buf[0] = WT901_HEADER;
    match *pkt {
        Wt901Packet::Accel(v) => {
            buf[1] = WT901_TYPE_ACCEL;
            write_i16_le(&mut buf, 2, v.x, ACCEL_SCALE);
            write_i16_le(&mut buf, 4, v.y, ACCEL_SCALE);
            write_i16_le(&mut buf, 6, v.z, ACCEL_SCALE);
        }
        Wt901Packet::Gyro(v) => {
            buf[1] = WT901_TYPE_GYRO;
            write_i16_le(&mut buf, 2, v.x, GYRO_SCALE);
            write_i16_le(&mut buf, 4, v.y, GYRO_SCALE);
            write_i16_le(&mut buf, 6, v.z, GYRO_SCALE);
        }
        Wt901Packet::Orientation(o) => {
            buf[1] = WT901_TYPE_ANGLE;
            write_i16_le(&mut buf, 2, o.roll.as_f64(), ANGLE_SCALE);
            write_i16_le(&mut buf, 4, o.pitch.as_f64(), ANGLE_SCALE);
            write_i16_le(&mut buf, 6, o.yaw.as_f64(), ANGLE_SCALE);
        }
    }
    let csum = buf
        .get(..WT901_PACKET_LEN - 1)
        .map(wt901_checksum)
        .unwrap_or(0);
    buf[WT901_PACKET_LEN - 1] = csum;
    buf
}

/// Combines separate accel, gyro, and orientation WT901 packets into complete `ImuSample`s.
#[derive(Clone, Debug, Default)]
pub struct Wt901Assembler {
    accel: Vec3,
    gyro: Vec3,
    orientation: OrientationRpy,
    has_accel: bool,
    has_gyro: bool,
    has_orientation: bool,
}

impl Wt901Assembler {
    pub const fn new() -> Self {
        Self {
            accel: Vec3::new(0.0, 0.0, 0.0),
            gyro: Vec3::new(0.0, 0.0, 0.0),
            orientation: OrientationRpy::new(
                Radians::new(0.0),
                Radians::new(0.0),
                Radians::new(0.0),
            ),
            has_accel: false,
            has_gyro: false,
            has_orientation: false,
        }
    }

    pub fn reset(&mut self) {
        self.has_accel = false;
        self.has_gyro = false;
        self.has_orientation = false;
    }

    /// Feeds one 11-byte WT901 packet; returns `Ok(Some(ImuSample))` once all 3 packet types arrive.
    pub fn feed_packet(
        &mut self,
        raw: &[u8; WT901_PACKET_LEN],
        now: TimestampNs,
    ) -> Result<Option<ImuSample>, CoreError> {
        match parse_wt901_packet(raw)? {
            Wt901Packet::Accel(v) => {
                self.accel = v;
                self.has_accel = true;
            }
            Wt901Packet::Gyro(v) => {
                self.gyro = v;
                self.has_gyro = true;
            }
            Wt901Packet::Orientation(o) => {
                self.orientation = o;
                self.has_orientation = true;
            }
        }

        if self.has_accel && self.has_gyro && self.has_orientation {
            let sample = ImuSample {
                timestamp: now,
                accel: self.accel,
                gyro: self.gyro,
                orientation: self.orientation,
            };
            self.reset();
            Ok(Some(sample))
        } else {
            Ok(None)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn wt901_encode_decode_roundtrip_and_checksum_error() {
        let accel = Wt901Packet::Accel(Vec3::new(0.0, 0.0, GRAVITY_MPS2));
        let wire_a = encode_wt901_packet(&accel);
        match parse_wt901_packet(&wire_a).expect("accel") {
            Wt901Packet::Accel(v) => assert!((v.z - GRAVITY_MPS2).abs() < 0.01),
            _ => panic!("expected accel"),
        }

        let gyro = Wt901Packet::Gyro(Vec3::new(0.0, 0.0, 1.5));
        let wire_g = encode_wt901_packet(&gyro);
        match parse_wt901_packet(&wire_g).expect("gyro") {
            Wt901Packet::Gyro(v) => assert!((v.z - 1.5).abs() < 0.01),
            _ => panic!("expected gyro"),
        }

        let orient = Wt901Packet::Orientation(OrientationRpy::new(
            Radians::new(0.1),
            Radians::new(-0.2),
            Radians::new(1.0),
        ));
        let wire_o = encode_wt901_packet(&orient);
        match parse_wt901_packet(&wire_o).expect("orient") {
            Wt901Packet::Orientation(o) => {
                assert!((o.roll.as_f64() - 0.1).abs() < 0.01);
                assert!((o.pitch.as_f64() + 0.2).abs() < 0.01);
                assert!((o.yaw.as_f64() - 1.0).abs() < 0.01);
            }
            _ => panic!("expected orientation"),
        }

        let mut corrupt = wire_a;
        corrupt[10] = corrupt[10].wrapping_add(1);
        assert_eq!(parse_wt901_packet(&corrupt), Err(CoreError::InvalidInput));
    }

    #[test]
    fn wt901_assembler_emits_only_when_all_three_arrive() {
        let mut asm = Wt901Assembler::new();
        let a = encode_wt901_packet(&Wt901Packet::Accel(Vec3::new(0.0, 0.0, GRAVITY_MPS2)));
        let g = encode_wt901_packet(&Wt901Packet::Gyro(Vec3::new(0.1, 0.2, 0.3)));
        let o = encode_wt901_packet(&Wt901Packet::Orientation(OrientationRpy::new(
            Radians::new(0.0),
            Radians::new(0.1),
            Radians::new(-0.5),
        )));

        assert_eq!(asm.feed_packet(&a, TimestampNs::from_millis(10)), Ok(None));
        assert_eq!(asm.feed_packet(&g, TimestampNs::from_millis(12)), Ok(None));
        let sample = asm
            .feed_packet(&o, TimestampNs::from_millis(14))
            .expect("valid")
            .expect("complete sample");
        assert_eq!(sample.timestamp, TimestampNs::from_millis(14));
        assert!((sample.accel.z - GRAVITY_MPS2).abs() < 0.01);
        assert!((sample.gyro.z - 0.3).abs() < 0.01);
        assert!((sample.orientation.yaw.as_f64() + 0.5).abs() < 0.01);
        // Flags must reset after emitting.
        assert_eq!(asm.feed_packet(&o, TimestampNs::from_millis(16)), Ok(None));
    }
}
