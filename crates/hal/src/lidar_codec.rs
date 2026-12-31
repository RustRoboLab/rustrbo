//! `#![no_std]` binary packet decoder and 360° scan assembler for the LD19 2D LiDAR.
//!
//! Packet layout (47 bytes, little-endian):
//! - Byte 0: header `0x54`
//! - Byte 1: `ver_len` `0x2C` (12 points per packet)
//! - Bytes 2..4: angular speed (deg/s)
//! - Bytes 4..6: start angle (0.01 deg)
//! - Bytes 6..42: 12 points × `[distance_mm: u16 LE, intensity: u8]`
//! - Bytes 42..44: end angle (0.01 deg)
//! - Bytes 44..46: timestamp (ms)
//! - Byte 46: CRC-8 (polynomial `0x4D`, init `0x00`)

use core::f64::consts::PI;

use rustrbo_core::sensors::{LaserScan, MAX_LASER_RAYS};
use rustrbo_core::traits::CoreError;
use rustrbo_core::units::{Meters, Radians, TimestampNs};
use serde::{Deserialize, Serialize};

pub const LD19_HEADER: u8 = 0x54;
pub const LD19_VER_LEN: u8 = 0x2C;
pub const LD19_POINTS_PER_PACKET: usize = 12;
pub const LD19_PACKET_LEN: usize = 47;
const LD19_CRC_POLY: u8 = 0x4D;
const FULL_CIRCLE_CDEG: u32 = 36_000;

/// Single range and signal-strength sample inside an LD19 packet.
#[derive(Copy, Clone, Debug, Default, Eq, PartialEq, Serialize, Deserialize)]
pub struct Ld19Point {
    pub distance_mm: u16,
    pub intensity: u8,
}

/// Decoded 47-byte LD19 packet carrying 12 radial distance measurements.
#[derive(Copy, Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct Ld19Packet {
    pub speed_dps: u16,
    pub start_angle_cdeg: u16,
    pub end_angle_cdeg: u16,
    pub timestamp_ms: u16,
    pub points: [Ld19Point; LD19_POINTS_PER_PACKET],
}

/// Computes the LD19 CRC-8 checksum using polynomial `0x4D`.
pub fn ld19_crc8(bytes: &[u8]) -> u8 {
    let mut crc = 0u8;
    for &byte in bytes {
        crc ^= byte;
        for _ in 0..8 {
            if (crc & 0x80) != 0 {
                crc = (crc << 1) ^ LD19_CRC_POLY;
            } else {
                crc <<= 1;
            }
        }
    }
    crc
}

#[inline]
fn read_u16_le(buf: &[u8], offset: usize) -> Result<u16, CoreError> {
    let lo = *buf.get(offset).ok_or(CoreError::InvalidInput)?;
    let hi = *buf.get(offset + 1).ok_or(CoreError::InvalidInput)?;
    Ok(u16::from_le_bytes([lo, hi]))
}

#[inline]
fn write_u16_le(buf: &mut [u8], offset: usize, value: u16) {
    let [lo, hi] = value.to_le_bytes();
    if let Some(dst) = buf.get_mut(offset) {
        *dst = lo;
    }
    if let Some(dst) = buf.get_mut(offset + 1) {
        *dst = hi;
    }
}

/// Parses and validates a raw 47-byte LD19 LiDAR frame.
pub fn parse_ld19_packet(raw: &[u8; LD19_PACKET_LEN]) -> Result<Ld19Packet, CoreError> {
    if raw.first().copied() != Some(LD19_HEADER) {
        return Err(CoreError::InvalidInput);
    }
    if raw.get(1).copied() != Some(LD19_VER_LEN) {
        return Err(CoreError::InvalidInput);
    }

    let payload = raw
        .get(..LD19_PACKET_LEN - 1)
        .ok_or(CoreError::InvalidInput)?;
    let expected_crc = *raw
        .get(LD19_PACKET_LEN - 1)
        .ok_or(CoreError::InvalidInput)?;
    if ld19_crc8(payload) != expected_crc {
        return Err(CoreError::InvalidInput);
    }

    let speed_dps = read_u16_le(raw, 2)?;
    let start_angle_cdeg = read_u16_le(raw, 4)?;
    let mut points = [Ld19Point::default(); LD19_POINTS_PER_PACKET];
    for (i, slot) in points.iter_mut().enumerate() {
        let base = 6 + i * 3;
        let distance_mm = read_u16_le(raw, base)?;
        let intensity = *raw.get(base + 2).ok_or(CoreError::InvalidInput)?;
        *slot = Ld19Point {
            distance_mm,
            intensity,
        };
    }
    let end_angle_cdeg = read_u16_le(raw, 42)?;
    let timestamp_ms = read_u16_le(raw, 44)?;

    Ok(Ld19Packet {
        speed_dps,
        start_angle_cdeg,
        end_angle_cdeg,
        timestamp_ms,
        points,
    })
}

/// Encodes an `Ld19Packet` into its 47-byte wire representation with CRC-8.
pub fn encode_ld19_packet(pkt: &Ld19Packet) -> [u8; LD19_PACKET_LEN] {
    let mut buf = [0u8; LD19_PACKET_LEN];
    buf[0] = LD19_HEADER;
    buf[1] = LD19_VER_LEN;
    write_u16_le(&mut buf, 2, pkt.speed_dps);
    write_u16_le(&mut buf, 4, pkt.start_angle_cdeg);
    for (i, pt) in pkt.points.iter().enumerate() {
        let base = 6 + i * 3;
        write_u16_le(&mut buf, base, pt.distance_mm);
        if let Some(slot) = buf.get_mut(base + 2) {
            *slot = pt.intensity;
        }
    }
    write_u16_le(&mut buf, 42, pkt.end_angle_cdeg);
    write_u16_le(&mut buf, 44, pkt.timestamp_ms);

    let crc = buf.get(..LD19_PACKET_LEN - 1).map(ld19_crc8).unwrap_or(0);
    buf[LD19_PACKET_LEN - 1] = crc;
    buf
}

/// Fixed-capacity 360° degree-bin accumulator assembling LD19 packets into `LaserScan` frames.
#[derive(Clone, Debug)]
pub struct Ld19ScanAssembler {
    min_intensity: u8,
    range_min: Meters,
    range_max: Meters,
    bins: [f32; MAX_LASER_RAYS],
    prev_end_angle_cdeg: Option<u16>,
}

impl Ld19ScanAssembler {
    /// Creates an assembler filtering out low-intensity and out-of-range measurements.
    pub const fn new(min_intensity: u8, range_min: Meters, range_max: Meters) -> Self {
        Self {
            min_intensity,
            range_min,
            range_max,
            bins: [f32::INFINITY; MAX_LASER_RAYS],
            prev_end_angle_cdeg: None,
        }
    }

    /// Clears accumulated range bins and revolution tracking.
    pub fn reset(&mut self) {
        self.bins = [f32::INFINITY; MAX_LASER_RAYS];
        self.prev_end_angle_cdeg = None;
    }

    /// Feeds one decoded LD19 packet and emits a complete 360-ray `LaserScan` when a revolution wraps.
    pub fn push_packet(&mut self, pkt: &Ld19Packet, now: TimestampNs) -> Option<LaserScan> {
        let mut completed = None;
        if let Some(prev_end) = self.prev_end_angle_cdeg
            && pkt.start_angle_cdeg < prev_end
        {
            completed = Some(self.flush_scan(now));
        }

        let start = u32::from(pkt.start_angle_cdeg % (FULL_CIRCLE_CDEG as u16));
        let end = u32::from(pkt.end_angle_cdeg % (FULL_CIRCLE_CDEG as u16));
        let span = if end >= start {
            end - start
        } else {
            FULL_CIRCLE_CDEG + end - start
        };
        let denom = (LD19_POINTS_PER_PACKET.saturating_sub(1)) as u32;
        let min_r = self.range_min.as_f64();
        let max_r = self.range_max.as_f64();

        for (i, pt) in pkt.points.iter().enumerate() {
            if pt.intensity < self.min_intensity || pt.distance_mm == 0 {
                continue;
            }
            let dist_m = f64::from(pt.distance_mm) * 0.001;
            if dist_m < min_r || dist_m > max_r {
                continue;
            }
            let angle_cdeg = (start + (span.saturating_mul(i as u32)) / denom) % FULL_CIRCLE_CDEG;
            let bin = ((angle_cdeg / 100) as usize).min(MAX_LASER_RAYS - 1);
            if let Some(slot) = self.bins.get_mut(bin)
                && (dist_m as f32) < *slot
            {
                *slot = dist_m as f32;
            }
        }

        self.prev_end_angle_cdeg = Some(pkt.end_angle_cdeg);
        completed
    }

    fn flush_scan(&mut self, now: TimestampNs) -> LaserScan {
        let angle_inc = (2.0 * PI) / (MAX_LASER_RAYS as f64);
        let mut scan = LaserScan::new(
            now,
            Radians::new(0.0),
            Radians::new(angle_inc),
            self.range_min,
            self.range_max,
        );
        for &r in &self.bins {
            let _ = scan.push_range(r);
        }
        self.bins = [f32::INFINITY; MAX_LASER_RAYS];
        scan
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample_packet(start_cdeg: u16, end_cdeg: u16, dist_mm: u16, intensity: u8) -> Ld19Packet {
        Ld19Packet {
            speed_dps: 3600,
            start_angle_cdeg: start_cdeg,
            end_angle_cdeg: end_cdeg,
            timestamp_ms: 1234,
            points: [Ld19Point {
                distance_mm: dist_mm,
                intensity,
            }; LD19_POINTS_PER_PACKET],
        }
    }

    #[test]
    fn ld19_encode_decode_roundtrip_and_crc_validation() {
        let pkt = sample_packet(1000, 2100, 1500, 200);
        let wire = encode_ld19_packet(&pkt);
        let parsed = parse_ld19_packet(&wire).expect("valid packet");
        assert_eq!(parsed, pkt);

        let mut bad_crc = wire;
        bad_crc[LD19_PACKET_LEN - 1] ^= 0x01;
        assert_eq!(parse_ld19_packet(&bad_crc), Err(CoreError::InvalidInput));

        let mut bad_header = wire;
        bad_header[0] = 0x55;
        assert_eq!(parse_ld19_packet(&bad_header), Err(CoreError::InvalidInput));
    }

    #[test]
    fn ld19_assembler_emits_filtered_360_scan_on_wraparound() {
        let mut asm = Ld19ScanAssembler::new(50, Meters::new(0.1), Meters::new(10.0));
        // Valid 2.0 m rays from 0° to 30°.
        let p1 = sample_packet(0, 3000, 2000, 180);
        // Low-intensity noise ray that must be ignored.
        let p2 = sample_packet(3100, 6000, 500, 10);
        // Out-of-range ray (15 m > max 10 m) that must be ignored.
        let p3 = sample_packet(6100, 35_000, 15_000, 220);
        // Next revolution starts at 0° (< prev_end 350°), triggering emission.
        let p4 = sample_packet(0, 1000, 1200, 200);

        assert!(asm.push_packet(&p1, TimestampNs::from_millis(10)).is_none());
        assert!(asm.push_packet(&p2, TimestampNs::from_millis(20)).is_none());
        assert!(asm.push_packet(&p3, TimestampNs::from_millis(30)).is_none());

        let scan = asm
            .push_packet(&p4, TimestampNs::from_millis(40))
            .expect("scan emitted on wrap");
        assert_eq!(scan.len(), MAX_LASER_RAYS);
        let min_r = scan.min_valid_range().expect("valid min range").as_f64();
        assert!((min_r - 2.0).abs() < 0.01, "expected ~2.0 m, got {min_r}");
        assert!((f64::from(scan.ranges()[0]) - 2.0).abs() < 0.01);
        assert!(scan.ranges()[35].is_infinite());
    }
}
