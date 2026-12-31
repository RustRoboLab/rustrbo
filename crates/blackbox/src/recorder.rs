//! Async Tokio recorder handle, background writer task, and offline replayer.

use std::fs::File;
use std::io::BufWriter;
use std::path::Path;
use std::sync::Arc;
use std::sync::atomic::{AtomicU64, Ordering};

use tokio::sync::mpsc;
use tokio::task::JoinHandle;

use crate::BlackboxError;
use crate::mcap_wire::{McapContents, McapWriter, read_mcap_file};
use crate::records::{BlackboxRecord, EdgeCasePolicy, EdgeCaseTag};

/// Configuration for `BlackboxRecorder`.
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct RecorderConfig {
    pub channel_capacity: usize,
    pub edge_case_policy: EdgeCasePolicy,
}

impl Default for RecorderConfig {
    fn default() -> Self {
        Self {
            channel_capacity: 1024,
            edge_case_policy: EdgeCasePolicy::default(),
        }
    }
}

/// Summary counters returned when a recorder finishes flushing its MCAP file.
#[derive(Copy, Clone, Debug, Default, Eq, PartialEq)]
pub struct RecorderStats {
    pub records_written: u64,
    pub edge_cases_tagged: u64,
    pub dropped_records: u64,
}

enum RecorderMsg {
    Record(BlackboxRecord),
    ManualEdgeCase(EdgeCaseTag),
}

/// Cloneable producer handle feeding the async blackbox writer task.
#[derive(Clone)]
pub struct BlackboxHandle {
    tx: mpsc::Sender<RecorderMsg>,
    dropped: Arc<AtomicU64>,
}

impl BlackboxHandle {
    /// Non-blocking enqueue suitable for System 0 / hot paths.
    ///
    /// Returns `false` and increments `dropped_records` when the bounded channel is full.
    pub fn try_record(&self, record: BlackboxRecord) -> bool {
        if self.tx.try_send(RecorderMsg::Record(record)).is_ok() {
            true
        } else {
            self.dropped.fetch_add(1, Ordering::Relaxed);
            false
        }
    }

    /// Async enqueue with backpressure when running in System 1 tasks.
    pub async fn record(&self, record: BlackboxRecord) -> Result<(), BlackboxError> {
        self.tx
            .send(RecorderMsg::Record(record))
            .await
            .map_err(|_| BlackboxError::ChannelClosed)
    }

    /// Enqueues a manual edge-case annotation without blocking.
    pub fn tag_edge_case(&self, tag: EdgeCaseTag) -> bool {
        if self.tx.try_send(RecorderMsg::ManualEdgeCase(tag)).is_ok() {
            true
        } else {
            self.dropped.fetch_add(1, Ordering::Relaxed);
            false
        }
    }

    /// Returns total records dropped due to full channel or closed receiver.
    #[inline]
    pub fn dropped_records(&self) -> u64 {
        self.dropped.load(Ordering::Relaxed)
    }
}

/// Background Tokio task writing records and edge-case tags to an MCAP file.
pub struct BlackboxRecorder {
    dropped: Arc<AtomicU64>,
    task: JoinHandle<Result<RecorderStats, BlackboxError>>,
}

impl BlackboxRecorder {
    /// Opens `path`, writes the MCAP header, and spawns the background writer task.
    pub fn start(
        path: impl AsRef<Path>,
        config: RecorderConfig,
    ) -> Result<(BlackboxHandle, Self), BlackboxError> {
        let file = File::create(path)?;
        let writer = BufWriter::new(file);
        let mut mcap = McapWriter::new(writer)?;

        let cap = config.channel_capacity.max(1);
        let (tx, mut rx) = mpsc::channel::<RecorderMsg>(cap);
        let dropped = Arc::new(AtomicU64::new(0));
        let policy = config.edge_case_policy;

        let task = tokio::spawn(async move {
            let mut stats = RecorderStats::default();
            while let Some(msg) = rx.recv().await {
                match msg {
                    RecorderMsg::Record(rec) => {
                        mcap.write_blackbox_record(&rec)?;
                        stats.records_written = stats.records_written.saturating_add(1);
                        if let Some(tag) = policy.evaluate(&rec) {
                            mcap.write_edge_case(&tag)?;
                            stats.edge_cases_tagged = stats.edge_cases_tagged.saturating_add(1);
                        }
                    }
                    RecorderMsg::ManualEdgeCase(tag) => {
                        mcap.write_edge_case(&tag)?;
                        stats.edge_cases_tagged = stats.edge_cases_tagged.saturating_add(1);
                    }
                }
            }
            let _ = mcap.finish()?;
            Ok(stats)
        });

        let handle = BlackboxHandle {
            tx,
            dropped: Arc::clone(&dropped),
        };
        Ok((handle, Self { dropped, task }))
    }

    /// Waits for all cloned `BlackboxHandle`s to drop, then flushes the MCAP footer.
    pub async fn shutdown(self) -> Result<RecorderStats, BlackboxError> {
        let mut stats = self
            .task
            .await
            .map_err(|e| BlackboxError::TaskJoin(e.to_string()))??;
        stats.dropped_records = self.dropped.load(Ordering::Relaxed);
        Ok(stats)
    }
}

/// Deterministic offline replayer iterating recorded MCAP messages with `dt_ns`.
#[derive(Clone, Debug)]
pub struct BlackboxReplayer {
    contents: McapContents,
    cursor: usize,
    prev_timestamp_ns: Option<u64>,
}

impl BlackboxReplayer {
    /// Loads and validates an MCAP file from disk for offline replay.
    pub fn open(path: impl AsRef<Path>) -> Result<Self, BlackboxError> {
        let contents = read_mcap_file(path)?;
        Ok(Self {
            contents,
            cursor: 0,
            prev_timestamp_ns: None,
        })
    }

    #[inline]
    pub fn records(&self) -> &[BlackboxRecord] {
        &self.contents.records
    }

    #[inline]
    pub fn edge_cases(&self) -> &[EdgeCaseTag] {
        &self.contents.edge_cases
    }

    #[inline]
    pub fn channels(&self) -> &[(u16, String)] {
        &self.contents.channels
    }

    #[inline]
    pub fn len(&self) -> usize {
        self.contents.records.len()
    }

    #[inline]
    pub fn is_empty(&self) -> bool {
        self.contents.records.is_empty()
    }

    /// Rewinds the replay cursor back to the first record.
    pub fn reset(&mut self) {
        self.cursor = 0;
        self.prev_timestamp_ns = None;
    }

    /// Returns the next record and elapsed nanoseconds since the previous record.
    pub fn next_with_delta(&mut self) -> Option<(&BlackboxRecord, u64)> {
        let record = self.contents.records.get(self.cursor)?;
        self.cursor = self.cursor.saturating_add(1);
        let ts = record.timestamp().as_u64();
        let dt_ns = match self.prev_timestamp_ns {
            Some(prev) => ts.saturating_sub(prev),
            None => 0,
        };
        self.prev_timestamp_ns = Some(ts);
        Some((record, dt_ns))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mcap_wire::{MCAP_MAGIC, read_mcap_bytes};
    use crate::records::EdgeCaseReason;
    use rustrbo_core::geometry::{OrientationRpy, Pose3D, Twist, Vec3};
    use rustrbo_core::locomotion::{GaitType, LocomotionCommand, WheelOdometry};
    use rustrbo_core::safety::{FaultKind, HealthStatus, SafetyState};
    use rustrbo_core::sensors::{
        BoundingBox2D, Detection, DetectionClass, ImuSample, LaserScan, PerceptionFrame,
    };
    use rustrbo_core::units::{Meters, MetersPerSecond, Radians, RadiansPerSecond, TimestampNs};
    use std::path::PathBuf;

    fn temp_mcap_path(name: &str) -> PathBuf {
        let pid = std::process::id();
        let nanos = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map(|d| d.as_nanos())
            .unwrap_or(0);
        std::env::temp_dir().join(format!("rustrbo_{name}_{pid}_{nanos}.mcap"))
    }

    #[tokio::test]
    async fn async_mcap_roundtrip_120_records_and_deltas() {
        let path = temp_mcap_path("roundtrip");
        let (handle, recorder) =
            BlackboxRecorder::start(&path, RecorderConfig::default()).expect("start recorder");

        let mut expected = Vec::new();
        for i in 0u64..120 {
            let ts = TimestampNs::from_millis(i * 10);
            let rec = match i % 6 {
                0 => BlackboxRecord::Imu(ImuSample {
                    timestamp: ts,
                    accel: Vec3::new(0.0, 0.0, 9.81),
                    gyro: Vec3::new(0.0, 0.0, 0.125 * (i as f64)),
                    orientation: OrientationRpy::default(),
                }),
                1 => {
                    let mut scan = LaserScan::new(
                        ts,
                        Radians::new(-1.0),
                        Radians::new(0.1),
                        Meters::new(0.1),
                        Meters::new(10.0),
                    );
                    scan.push_range(2.5);
                    scan.push_range(3.2);
                    BlackboxRecord::LaserScan(Box::new(scan))
                }
                2 => BlackboxRecord::WheelOdometry(WheelOdometry {
                    timestamp: ts,
                    left_vel: MetersPerSecond::new(0.5),
                    right_vel: MetersPerSecond::new(0.75),
                    left_dist: Meters::new((i as f64) * 0.015_625),
                    right_dist: Meters::new((i as f64) * 0.031_25),
                }),
                3 => BlackboxRecord::Pose {
                    timestamp: ts,
                    pose: Pose3D::new(
                        Vec3::new(i as f64 * 0.0625, 0.0, 0.25),
                        OrientationRpy::default(),
                    ),
                },
                4 => BlackboxRecord::Command(LocomotionCommand {
                    timestamp: ts,
                    twist: Twist::new(
                        MetersPerSecond::new(0.5),
                        MetersPerSecond::new(0.0),
                        RadiansPerSecond::new(0.1),
                    ),
                    body_height: Some(Meters::new(0.28)),
                    body_pitch: None,
                    step_height: None,
                    gait: GaitType::Trot,
                }),
                _ => BlackboxRecord::Health(HealthStatus::new(SafetyState::Autonomous, None, ts)),
            };
            handle.record(rec.clone()).await.expect("enqueue");
            expected.push(rec);
        }

        drop(handle);
        let stats = recorder.shutdown().await.expect("shutdown");
        assert_eq!(stats.records_written, 120);
        assert_eq!(stats.edge_cases_tagged, 0);
        assert_eq!(stats.dropped_records, 0);

        let raw = std::fs::read(&path).expect("read raw bytes");
        assert!(raw.starts_with(&MCAP_MAGIC));
        assert!(raw.ends_with(&MCAP_MAGIC));

        let mut replayer = BlackboxReplayer::open(&path).expect("open replayer");
        assert_eq!(replayer.len(), 120);
        assert!(replayer.edge_cases().is_empty());

        for (idx, exp) in expected.iter().enumerate() {
            let (got, dt_ns) = replayer.next_with_delta().expect("record present");
            assert_eq!(got, exp);
            if idx == 0 {
                assert_eq!(dt_ns, 0);
            } else {
                assert_eq!(dt_ns, 10_000_000);
            }
        }
        assert!(replayer.next_with_delta().is_none());

        let _ = std::fs::remove_file(&path);
    }

    #[tokio::test]
    async fn automatic_edge_case_tagging_for_ai_and_safety() {
        let path = temp_mcap_path("edge_cases");
        let (handle, recorder) =
            BlackboxRecorder::start(&path, RecorderConfig::default()).expect("start recorder");

        // High-confidence detection: must NOT tag.
        let mut confident = PerceptionFrame::new(TimestampNs::from_millis(10), 8.0);
        confident.push(Detection {
            class: DetectionClass::Person,
            confidence: 0.95,
            bbox: BoundingBox2D::default(),
            distance_estimate: Some(Meters::new(2.0)),
        });
        handle
            .record(BlackboxRecord::Perception(Box::new(confident)))
            .await
            .expect("send confident");

        // Uncertain detection (0.45 in (0.3, 0.6)): MUST tag.
        let mut uncertain = PerceptionFrame::new(TimestampNs::from_millis(20), 9.0);
        uncertain.push(Detection {
            class: DetectionClass::Stairs,
            confidence: 0.45,
            bbox: BoundingBox2D::default(),
            distance_estimate: Some(Meters::new(1.5)),
        });
        handle
            .record(BlackboxRecord::Perception(Box::new(uncertain)))
            .await
            .expect("send uncertain");

        // Normal Autonomous health: must NOT tag.
        handle
            .record(BlackboxRecord::Health(HealthStatus::new(
                SafetyState::Autonomous,
                None,
                TimestampNs::from_millis(30),
            )))
            .await
            .expect("send healthy");

        // EmergencyStop with CollisionImminent: MUST tag.
        handle
            .record(BlackboxRecord::Health(HealthStatus::new(
                SafetyState::EmergencyStop,
                Some(FaultKind::CollisionImminent),
                TimestampNs::from_millis(40),
            )))
            .await
            .expect("send estop");

        drop(handle);
        let stats = recorder.shutdown().await.expect("shutdown");
        assert_eq!(stats.records_written, 4);
        assert_eq!(stats.edge_cases_tagged, 2);

        let replayer = BlackboxReplayer::open(&path).expect("replayer");
        assert_eq!(replayer.edge_cases().len(), 2);
        assert!(matches!(
            replayer.edge_cases()[0].reason,
            EdgeCaseReason::LowAiConfidence { .. }
        ));
        assert!(matches!(
            replayer.edge_cases()[1].reason,
            EdgeCaseReason::SafetyIntervention {
                state: SafetyState::EmergencyStop,
                fault: Some(FaultKind::CollisionImminent),
            }
        ));

        let _ = std::fs::remove_file(&path);
    }

    #[test]
    fn corrupt_and_truncated_mcap_inputs_fail_gracefully() {
        assert!(matches!(
            read_mcap_bytes(&[]),
            Err(BlackboxError::CorruptMcap(_))
        ));
        assert!(matches!(
            read_mcap_bytes(b"NOT_MCAP_AT_ALL_1234"),
            Err(BlackboxError::CorruptMcap(_))
        ));

        let mut truncated = Vec::new();
        truncated.extend_from_slice(&MCAP_MAGIC);
        truncated.push(0x01); // OP_HEADER
        truncated.extend_from_slice(&100u64.to_le_bytes()); // claims 100 bytes
        truncated.extend_from_slice(&[0u8; 4]);
        truncated.extend_from_slice(&MCAP_MAGIC);
        assert!(matches!(
            read_mcap_bytes(&truncated),
            Err(BlackboxError::CorruptMcap(_))
        ));

        let mut bad_utf8 = Vec::new();
        bad_utf8.extend_from_slice(&MCAP_MAGIC);
        // Header
        bad_utf8.push(0x01);
        bad_utf8.extend_from_slice(&0u64.to_le_bytes());
        // Channel with invalid UTF-8 topic
        let mut ch = Vec::new();
        ch.extend_from_slice(&1u16.to_le_bytes());
        ch.extend_from_slice(&0u16.to_le_bytes());
        ch.extend_from_slice(&2u32.to_le_bytes());
        ch.extend_from_slice(&[0xFF, 0xFE]);
        bad_utf8.push(0x04);
        bad_utf8.extend_from_slice(&(ch.len() as u64).to_le_bytes());
        bad_utf8.extend_from_slice(&ch);
        bad_utf8.extend_from_slice(&MCAP_MAGIC);
        assert!(matches!(
            read_mcap_bytes(&bad_utf8),
            Err(BlackboxError::CorruptMcap(_))
        ));
    }

    #[test]
    fn non_blocking_try_record_counts_dropped_when_full() {
        let (tx, mut rx) = mpsc::channel::<RecorderMsg>(2);
        let handle = BlackboxHandle {
            tx,
            dropped: Arc::new(AtomicU64::new(0)),
        };

        let sample = BlackboxRecord::Health(HealthStatus::new(
            SafetyState::Idle,
            None,
            TimestampNs::from_millis(1),
        ));
        assert!(handle.try_record(sample.clone()));
        assert!(handle.try_record(sample.clone()));
        assert!(!handle.try_record(sample));
        assert_eq!(handle.dropped_records(), 1);
        assert!(rx.try_recv().is_ok());
    }
}
