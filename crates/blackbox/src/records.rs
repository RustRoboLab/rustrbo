//! Blackbox record envelope and automatic edge-case tagging policy.

use rustrbo_core::geometry::Pose3D;
use rustrbo_core::locomotion::{LocomotionCommand, QuadrupedState, WheelOdometry};
use rustrbo_core::safety::{FaultKind, HealthStatus, SafetyState};
use rustrbo_core::sensors::{BatteryState, ImuSample, LaserScan, PerceptionFrame};
use rustrbo_core::units::TimestampNs;
use serde::{Deserialize, Serialize};

/// Unified telemetry/sensor/control message stored inside a blackbox MCAP file.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum BlackboxRecord {
    Imu(ImuSample),
    LaserScan(Box<LaserScan>),
    WheelOdometry(WheelOdometry),
    QuadrupedState(Box<QuadrupedState>),
    Pose {
        timestamp: TimestampNs,
        pose: Pose3D,
    },
    Command(LocomotionCommand),
    Health(HealthStatus),
    Battery(BatteryState),
    Perception(Box<PerceptionFrame>),
}

impl BlackboxRecord {
    /// Returns the MCAP topic name associated with this record variant.
    pub const fn topic(&self) -> &'static str {
        match self {
            Self::Imu(_) => "/imu",
            Self::LaserScan(_) => "/lidar/scan",
            Self::WheelOdometry(_) => "/odom/wheels",
            Self::QuadrupedState(_) => "/quadruped/state",
            Self::Pose { .. } => "/estimation/pose",
            Self::Command(_) => "/control/command",
            Self::Health(_) => "/safety/health",
            Self::Battery(_) => "/battery",
            Self::Perception(_) => "/perception/detections",
        }
    }

    /// Returns the stable numeric MCAP channel id associated with this variant.
    pub const fn channel_id(&self) -> u16 {
        match self {
            Self::Imu(_) => 1,
            Self::LaserScan(_) => 2,
            Self::WheelOdometry(_) => 3,
            Self::QuadrupedState(_) => 4,
            Self::Pose { .. } => 5,
            Self::Command(_) => 6,
            Self::Health(_) => 7,
            Self::Battery(_) => 8,
            Self::Perception(_) => 9,
        }
    }

    /// Returns the monotonic timestamp associated with this record.
    pub const fn timestamp(&self) -> TimestampNs {
        match self {
            Self::Imu(s) => s.timestamp,
            Self::LaserScan(s) => s.timestamp,
            Self::WheelOdometry(s) => s.timestamp,
            Self::QuadrupedState(s) => s.timestamp,
            Self::Pose { timestamp, .. } => *timestamp,
            Self::Command(c) => c.timestamp,
            Self::Health(h) => h.last_update,
            Self::Battery(b) => b.timestamp,
            Self::Perception(p) => p.timestamp,
        }
    }
}

/// Reason a segment was flagged for offline replay or ML active learning.
#[derive(Copy, Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum EdgeCaseReason {
    LowAiConfidence {
        low: f32,
        high: f32,
    },
    SafetyIntervention {
        state: SafetyState,
        fault: Option<FaultKind>,
    },
    ManualTag,
}

/// Edge-case annotation written as an MCAP Metadata record.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct EdgeCaseTag {
    pub timestamp: TimestampNs,
    pub reason: EdgeCaseReason,
    pub topic: String,
    pub detail: String,
}

/// Policy deciding when incoming records automatically emit an `EdgeCaseTag`.
#[derive(Copy, Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct EdgeCasePolicy {
    pub low_confidence_min: f32,
    pub low_confidence_max: f32,
}

impl Default for EdgeCasePolicy {
    fn default() -> Self {
        Self {
            low_confidence_min: 0.3,
            low_confidence_max: 0.6,
        }
    }
}

impl EdgeCasePolicy {
    pub const fn new(low_confidence_min: f32, low_confidence_max: f32) -> Self {
        Self {
            low_confidence_min,
            low_confidence_max,
        }
    }

    /// Evaluates a record against automatic edge-case triggers.
    pub fn evaluate(&self, record: &BlackboxRecord) -> Option<EdgeCaseTag> {
        match record {
            BlackboxRecord::Perception(frame) => {
                if frame.has_uncertain_detection(self.low_confidence_min, self.low_confidence_max) {
                    Some(EdgeCaseTag {
                        timestamp: frame.timestamp,
                        reason: EdgeCaseReason::LowAiConfidence {
                            low: self.low_confidence_min,
                            high: self.low_confidence_max,
                        },
                        topic: record.topic().to_string(),
                        detail: format!(
                            "uncertain detection inside ({:.2}, {:.2})",
                            self.low_confidence_min, self.low_confidence_max
                        ),
                    })
                } else {
                    None
                }
            }
            BlackboxRecord::Health(health) if health.state.is_safe_stop() => Some(EdgeCaseTag {
                timestamp: health.last_update,
                reason: EdgeCaseReason::SafetyIntervention {
                    state: health.state,
                    fault: health.active_fault,
                },
                topic: record.topic().to_string(),
                detail: format!(
                    "safety intervention: state={:?} fault={:?}",
                    health.state, health.active_fault
                ),
            }),
            _ => None,
        }
    }
}
