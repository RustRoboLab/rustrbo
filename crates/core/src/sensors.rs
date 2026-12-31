//! Fixed-capacity, `no_std`-friendly sensor and perception frames.

use crate::geometry::{OrientationRpy, Vec3};
use crate::units::{Amperes, Meters, Radians, TimestampNs, Volts};
use core::fmt;
use serde::de::{self, MapAccess, SeqAccess, Visitor};
use serde::ser::SerializeStruct;
use serde::{Deserialize, Deserializer, Serialize, Serializer};

pub const MAX_LASER_RAYS: usize = 360;
pub const MAX_DETECTIONS: usize = 32;

/// Inertial Measurement Unit sample.
#[derive(Copy, Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct ImuSample {
    pub timestamp: TimestampNs,
    pub accel: Vec3,
    pub gyro: Vec3,
    pub orientation: OrientationRpy,
}

/// Battery telemetry sample used by the safety supervisor.
#[derive(Copy, Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct BatteryState {
    pub timestamp: TimestampNs,
    pub voltage: Volts,
    pub current: Amperes,
    /// State of charge normalized to `[0.0, 1.0]`.
    pub state_of_charge: f32,
}

/// Fixed-capacity 2D LiDAR scan buffer (zero heap allocation in System 0).
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct LaserScan {
    pub timestamp: TimestampNs,
    pub angle_min: Radians,
    pub angle_increment: Radians,
    pub range_min: Meters,
    pub range_max: Meters,
    ranges: [f32; MAX_LASER_RAYS],
    len: u16,
}

impl Default for LaserScan {
    fn default() -> Self {
        Self {
            timestamp: TimestampNs::ZERO,
            angle_min: Radians(0.0),
            angle_increment: Radians(0.0),
            range_min: Meters(0.0),
            range_max: Meters(0.0),
            ranges: [0.0; MAX_LASER_RAYS],
            len: 0,
        }
    }
}

impl LaserScan {
    /// Creates an empty scan with the given metadata.
    pub const fn new(
        timestamp: TimestampNs,
        angle_min: Radians,
        angle_increment: Radians,
        range_min: Meters,
        range_max: Meters,
    ) -> Self {
        Self {
            timestamp,
            angle_min,
            angle_increment,
            range_min,
            range_max,
            ranges: [0.0; MAX_LASER_RAYS],
            len: 0,
        }
    }

    #[inline]
    pub const fn len(&self) -> usize {
        self.len as usize
    }

    #[inline]
    pub const fn is_empty(&self) -> bool {
        self.len == 0
    }

    #[inline]
    pub fn ranges(&self) -> &[f32] {
        let count = (self.len as usize).min(MAX_LASER_RAYS);
        match self.ranges.get(..count) {
            Some(slice) => slice,
            None => &[],
        }
    }

    /// Appends a ray distance in meters. Returns `false` if the buffer is full.
    pub fn push_range(&mut self, range: f32) -> bool {
        let idx = self.len as usize;
        if let Some(slot) = self.ranges.get_mut(idx) {
            *slot = range;
            self.len = self.len.saturating_add(1);
            true
        } else {
            false
        }
    }

    /// Returns the angle for ray `index`, if within populated bounds.
    pub fn angle_at(&self, index: usize) -> Option<Radians> {
        if index < self.len() {
            Some(Radians(
                self.angle_min.as_f64() + self.angle_increment.as_f64() * (index as f64),
            ))
        } else {
            None
        }
    }

    /// Returns the minimum finite range within `[range_min, range_max]`.
    pub fn min_valid_range(&self) -> Option<Meters> {
        let min_r = self.range_min.as_f64();
        let max_r = self.range_max.as_f64();
        let mut best: Option<f64> = None;
        for &r in self.ranges() {
            let rf = f64::from(r);
            if rf.is_finite() && rf >= min_r && rf <= max_r {
                best = Some(match best {
                    Some(prev) if prev <= rf => prev,
                    _ => rf,
                });
            }
        }
        best.map(Meters)
    }
}

struct RangesSlice<'a>(&'a [f32]);

impl Serialize for RangesSlice<'_> {
    fn serialize<S: Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        self.0.serialize(serializer)
    }
}

impl Serialize for LaserScan {
    fn serialize<S: Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        let mut state = serializer.serialize_struct("LaserScan", 6)?;
        state.serialize_field("timestamp", &self.timestamp)?;
        state.serialize_field("angle_min", &self.angle_min)?;
        state.serialize_field("angle_increment", &self.angle_increment)?;
        state.serialize_field("range_min", &self.range_min)?;
        state.serialize_field("range_max", &self.range_max)?;
        state.serialize_field("ranges", &RangesSlice(self.ranges()))?;
        state.end()
    }
}

struct RangesArrayVisitor;

impl<'de> Visitor<'de> for RangesArrayVisitor {
    type Value = ([f32; MAX_LASER_RAYS], u16);

    fn expecting(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            formatter,
            "a sequence of at most {MAX_LASER_RAYS} f32 ranges"
        )
    }

    fn visit_seq<A: SeqAccess<'de>>(self, mut seq: A) -> Result<Self::Value, A::Error> {
        let mut arr = [0.0f32; MAX_LASER_RAYS];
        let mut len: usize = 0;
        while let Some(val) = seq.next_element::<f32>()? {
            if let Some(slot) = arr.get_mut(len) {
                *slot = val;
                len += 1;
            } else {
                return Err(de::Error::invalid_length(len + 1, &self));
            }
        }
        Ok((arr, len as u16))
    }
}

struct RangesBuffer([f32; MAX_LASER_RAYS], u16);

impl<'de> Deserialize<'de> for RangesBuffer {
    fn deserialize<D: Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        let (arr, len) = deserializer.deserialize_seq(RangesArrayVisitor)?;
        Ok(Self(arr, len))
    }
}

impl<'de> Deserialize<'de> for LaserScan {
    fn deserialize<D: Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        #[derive(Deserialize)]
        #[serde(field_identifier, rename_all = "snake_case")]
        enum Field {
            Timestamp,
            AngleMin,
            AngleIncrement,
            RangeMin,
            RangeMax,
            Ranges,
        }

        struct LaserScanVisitor;

        impl<'de> Visitor<'de> for LaserScanVisitor {
            type Value = LaserScan;

            fn expecting(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
                formatter.write_str("struct LaserScan")
            }

            fn visit_map<V: MapAccess<'de>>(self, mut map: V) -> Result<LaserScan, V::Error> {
                let mut timestamp = None;
                let mut angle_min = None;
                let mut angle_increment = None;
                let mut range_min = None;
                let mut range_max = None;
                let mut ranges_buf = None;

                while let Some(key) = map.next_key()? {
                    match key {
                        Field::Timestamp => timestamp = Some(map.next_value()?),
                        Field::AngleMin => angle_min = Some(map.next_value()?),
                        Field::AngleIncrement => angle_increment = Some(map.next_value()?),
                        Field::RangeMin => range_min = Some(map.next_value()?),
                        Field::RangeMax => range_max = Some(map.next_value()?),
                        Field::Ranges => ranges_buf = Some(map.next_value::<RangesBuffer>()?),
                    }
                }

                let timestamp = timestamp.ok_or_else(|| de::Error::missing_field("timestamp"))?;
                let angle_min = angle_min.ok_or_else(|| de::Error::missing_field("angle_min"))?;
                let angle_increment =
                    angle_increment.ok_or_else(|| de::Error::missing_field("angle_increment"))?;
                let range_min = range_min.ok_or_else(|| de::Error::missing_field("range_min"))?;
                let range_max = range_max.ok_or_else(|| de::Error::missing_field("range_max"))?;
                let RangesBuffer(ranges, len) =
                    ranges_buf.ok_or_else(|| de::Error::missing_field("ranges"))?;

                Ok(LaserScan {
                    timestamp,
                    angle_min,
                    angle_increment,
                    range_min,
                    range_max,
                    ranges,
                    len,
                })
            }
        }

        const FIELDS: &[&str] = &[
            "timestamp",
            "angle_min",
            "angle_increment",
            "range_min",
            "range_max",
            "ranges",
        ];
        deserializer.deserialize_struct("LaserScan", FIELDS, LaserScanVisitor)
    }
}

/// Normalized 2D bounding box in image coordinates.
#[derive(Copy, Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct BoundingBox2D {
    pub x_min: f32,
    pub y_min: f32,
    pub x_max: f32,
    pub y_max: f32,
}

/// Semantic object class emitted by perception models.
#[derive(Copy, Clone, Debug, Default, Eq, PartialEq, Hash, Serialize, Deserialize)]
pub enum DetectionClass {
    Person,
    Obstacle,
    Stairs,
    Doorway,
    DropOff,
    #[default]
    Unknown,
}

/// Single object detection result.
#[derive(Copy, Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Detection {
    pub class: DetectionClass,
    pub confidence: f32,
    pub bbox: BoundingBox2D,
    pub distance_estimate: Option<Meters>,
}

/// Fixed-capacity perception frame (zero heap allocation in hot paths).
#[derive(Copy, Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct PerceptionFrame {
    pub timestamp: TimestampNs,
    pub inference_latency_ms: f32,
    detections: [Option<Detection>; MAX_DETECTIONS],
    len: u8,
}

impl Default for PerceptionFrame {
    fn default() -> Self {
        Self::new(TimestampNs::ZERO, 0.0)
    }
}

impl PerceptionFrame {
    pub const fn new(timestamp: TimestampNs, inference_latency_ms: f32) -> Self {
        Self {
            timestamp,
            inference_latency_ms,
            detections: [None; MAX_DETECTIONS],
            len: 0,
        }
    }

    #[inline]
    pub const fn len(&self) -> usize {
        self.len as usize
    }

    #[inline]
    pub const fn is_empty(&self) -> bool {
        self.len == 0
    }

    /// Appends a detection. Returns `false` if the frame is at capacity (`MAX_DETECTIONS`).
    pub fn push(&mut self, detection: Detection) -> bool {
        let idx = self.len as usize;
        if let Some(slot) = self.detections.get_mut(idx) {
            *slot = Some(detection);
            self.len = self.len.saturating_add(1);
            true
        } else {
            false
        }
    }

    /// Returns a slice of populated detection slots.
    pub fn as_slice(&self) -> &[Option<Detection>] {
        let count = (self.len as usize).min(MAX_DETECTIONS);
        match self.detections.get(..count) {
            Some(s) => s,
            None => &[],
        }
    }

    /// Returns `true` if any detection has confidence strictly inside `(low, high)`.
    pub fn has_uncertain_detection(&self, low: f32, high: f32) -> bool {
        for det in self.as_slice().iter().flatten() {
            if det.confidence > low && det.confidence < high {
                return true;
            }
        }
        false
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn laser_scan_capacity_and_min_valid() {
        let mut scan = LaserScan::new(
            TimestampNs::from_millis(50),
            Radians(-1.0),
            Radians(0.1),
            Meters(0.2),
            Meters(10.0),
        );
        assert!(scan.is_empty());
        assert_eq!(scan.min_valid_range(), None);

        assert!(scan.push_range(0.05)); // below range_min
        assert!(scan.push_range(f32::NAN)); // invalid
        assert!(scan.push_range(2.5));
        assert!(scan.push_range(1.2));
        assert!(scan.push_range(25.0)); // above range_max

        assert_eq!(scan.len(), 5);
        assert_eq!(
            scan.min_valid_range().map(Meters::as_f64),
            Some(1.2_f32 as f64)
        );
        assert_eq!(scan.angle_at(0).map(Radians::as_f64), Some(-1.0));
        assert_eq!(scan.angle_at(5), None);

        for _ in 5..MAX_LASER_RAYS {
            assert!(scan.push_range(3.0));
        }
        assert_eq!(scan.len(), MAX_LASER_RAYS);
        assert!(!scan.push_range(3.0));
    }

    #[cfg(feature = "std")]
    #[test]
    fn laser_scan_serde_roundtrip() {
        let mut scan = LaserScan::new(
            TimestampNs::from_millis(123),
            Radians(-1.57),
            Radians(0.01),
            Meters(0.15),
            Meters(12.0),
        );
        scan.push_range(1.5);
        scan.push_range(2.25);
        scan.push_range(3.75);

        let json = serde_json::to_string(&scan).expect("serialize");
        let decoded: LaserScan = serde_json::from_str(&json).expect("deserialize");
        assert_eq!(decoded.timestamp, scan.timestamp);
        assert_eq!(decoded.len(), 3);
        assert_eq!(decoded.ranges(), &[1.5, 2.25, 3.75]);
    }

    #[cfg(feature = "std")]
    #[test]
    fn laser_scan_serde_rejects_overflow() {
        let over: std::vec::Vec<f32> = std::vec![1.0; MAX_LASER_RAYS + 1];
        let json = serde_json::json!({
            "timestamp": 1,
            "angle_min": 0.0,
            "angle_increment": 0.01,
            "range_min": 0.1,
            "range_max": 10.0,
            "ranges": over,
        });
        let err = serde_json::from_value::<LaserScan>(json);
        assert!(err.is_err());
    }

    #[test]
    fn perception_frame_capacity_and_uncertainty() {
        let mut frame = PerceptionFrame::new(TimestampNs::from_millis(10), 12.5);
        assert!(frame.is_empty());
        let det = Detection {
            class: DetectionClass::Stairs,
            confidence: 0.45,
            bbox: BoundingBox2D::default(),
            distance_estimate: Some(Meters::new(1.8)),
        };
        assert!(frame.push(det));
        assert!(frame.has_uncertain_detection(0.3, 0.6));
        assert!(!frame.has_uncertain_detection(0.5, 0.9));

        for _ in 1..MAX_DETECTIONS {
            assert!(frame.push(det));
        }
        assert_eq!(frame.len(), MAX_DETECTIONS);
        assert!(!frame.push(det));
    }
}
