//! ROS 2-compatible JSON message codecs and lossless `rustrbo-core` conversions.

use rustrbo_core::prelude::{
    FaultKind, FootContact, HealthStatus, ImuSample, JointId, JointRole, JointState, LaserScan,
    LegId, MAX_LASER_RAYS, Meters, MetersPerSecond, NUM_LEGS, NUM_QUADRUPED_JOINTS, NewtonMeters,
    OrientationRpy, Pose3D, QuadrupedState, Radians, RadiansPerSecond, SafetyState, TimestampNs,
    Twist, Vec3,
};
use serde::de::DeserializeOwned;
use serde::{Deserialize, Serialize};
use thiserror::Error;

const NS_PER_SEC: u64 = 1_000_000_000;

/// Errors emitted while encoding, decoding, or validating bridge payloads.
#[derive(Debug, Error)]
pub enum BridgeCodecError {
    #[error("json codec error: {0}")]
    Json(#[from] serde_json::Error),
    #[error("laser scan contains {count} rays, exceeding capacity {max}")]
    TooManyLaserRays { count: usize, max: usize },
    #[error("joint state array length {count} does not match expected {expected}")]
    InvalidJointCount { count: usize, expected: usize },
    #[error("unknown quadruped joint name: {0}")]
    UnknownJointName(String),
    #[error("duplicate quadruped joint name: {0}")]
    DuplicateJointName(String),
    #[error("non-finite floating point value in field `{0}`")]
    NonFiniteValue(&'static str),
}

#[inline]
fn ensure_finite(value: f64, field: &'static str) -> Result<f64, BridgeCodecError> {
    if value.is_finite() {
        Ok(value)
    } else {
        Err(BridgeCodecError::NonFiniteValue(field))
    }
}

/// ROS 2 `builtin_interfaces/msg/Time`.
#[derive(Copy, Clone, Debug, Default, Eq, PartialEq, Serialize, Deserialize)]
pub struct RosTime {
    pub sec: u32,
    pub nanosec: u32,
}

impl RosTime {
    /// Converts a monotonic `TimestampNs` into `(sec, nanosec)`, clamping `sec` to `u32::MAX`.
    #[inline]
    pub fn from_timestamp_ns(ts: TimestampNs) -> Self {
        let raw = ts.as_u64();
        let sec = (raw / NS_PER_SEC).min(u64::from(u32::MAX)) as u32;
        let nanosec = (raw % NS_PER_SEC) as u32;
        Self { sec, nanosec }
    }

    /// Converts back into a `TimestampNs` with saturating integer arithmetic.
    #[inline]
    pub const fn to_timestamp_ns(self) -> TimestampNs {
        TimestampNs::new(
            (self.sec as u64)
                .saturating_mul(NS_PER_SEC)
                .saturating_add(self.nanosec as u64),
        )
    }
}

/// ROS 2 `std_msgs/msg/Header`.
#[derive(Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct RosHeader {
    pub stamp: RosTime,
    pub frame_id: String,
}

impl RosHeader {
    pub fn new(timestamp: TimestampNs, frame_id: impl Into<String>) -> Self {
        Self {
            stamp: RosTime::from_timestamp_ns(timestamp),
            frame_id: frame_id.into(),
        }
    }
}

/// ROS 2 `geometry_msgs/msg/Vector3`.
#[derive(Copy, Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct RosVector3 {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

impl From<Vec3> for RosVector3 {
    fn from(v: Vec3) -> Self {
        Self {
            x: v.x,
            y: v.y,
            z: v.z,
        }
    }
}

impl RosVector3 {
    pub fn to_vec3(self, field: &'static str) -> Result<Vec3, BridgeCodecError> {
        Ok(Vec3::new(
            ensure_finite(self.x, field)?,
            ensure_finite(self.y, field)?,
            ensure_finite(self.z, field)?,
        ))
    }
}

/// ROS 2 `geometry_msgs/msg/Point`.
#[derive(Copy, Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct RosPoint {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

impl From<Vec3> for RosPoint {
    fn from(v: Vec3) -> Self {
        Self {
            x: v.x,
            y: v.y,
            z: v.z,
        }
    }
}

impl RosPoint {
    pub fn to_vec3(self, field: &'static str) -> Result<Vec3, BridgeCodecError> {
        Ok(Vec3::new(
            ensure_finite(self.x, field)?,
            ensure_finite(self.y, field)?,
            ensure_finite(self.z, field)?,
        ))
    }
}

/// ROS 2 `geometry_msgs/msg/Quaternion`.
#[derive(Copy, Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct RosQuaternion {
    pub x: f64,
    pub y: f64,
    pub z: f64,
    pub w: f64,
}

impl Default for RosQuaternion {
    fn default() -> Self {
        Self {
            x: 0.0,
            y: 0.0,
            z: 0.0,
            w: 1.0,
        }
    }
}

impl RosQuaternion {
    /// Converts ZYX extrinsic / XYZ intrinsic Euler angles to a unit quaternion.
    pub fn from_rpy(rpy: OrientationRpy) -> Self {
        let half_roll = 0.5 * rpy.roll.as_f64();
        let half_pitch = 0.5 * rpy.pitch.as_f64();
        let half_yaw = 0.5 * rpy.yaw.as_f64();

        let (sr, cr) = (half_roll.sin(), half_roll.cos());
        let (sp, cp) = (half_pitch.sin(), half_pitch.cos());
        let (sy, cy) = (half_yaw.sin(), half_yaw.cos());

        Self {
            x: sr * cp * cy - cr * sp * sy,
            y: cr * sp * cy + sr * cp * sy,
            z: cr * cp * sy - sr * sp * cy,
            w: cr * cp * cy + sr * sp * sy,
        }
    }

    /// Normalizes and converts this quaternion back to ZYX extrinsic / XYZ intrinsic Euler angles.
    pub fn to_rpy(self) -> Result<OrientationRpy, BridgeCodecError> {
        let x = ensure_finite(self.x, "orientation")?;
        let y = ensure_finite(self.y, "orientation")?;
        let z = ensure_finite(self.z, "orientation")?;
        let w = ensure_finite(self.w, "orientation")?;

        let norm = (x * x + y * y + z * z + w * w).sqrt();
        if !norm.is_finite() || norm <= 1e-12 {
            return Err(BridgeCodecError::NonFiniteValue("orientation"));
        }
        let (x, y, z, w) = (x / norm, y / norm, z / norm, w / norm);

        let sinr_cosp = 2.0 * (w * x + y * z);
        let cosr_cosp = 1.0 - 2.0 * (x * x + y * y);
        let roll = sinr_cosp.atan2(cosr_cosp);

        let sinp = (2.0 * (w * y - z * x)).clamp(-1.0, 1.0);
        let pitch = sinp.asin();

        let siny_cosp = 2.0 * (w * z + x * y);
        let cosy_cosp = 1.0 - 2.0 * (y * y + z * z);
        let yaw = siny_cosp.atan2(cosy_cosp);

        Ok(OrientationRpy::new(
            Radians(roll),
            Radians(pitch),
            Radians(yaw),
        ))
    }
}

/// Optional metadata wrapper pairing a topic and ROS 2 type name with a typed payload.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct RosEnvelope<T> {
    pub topic: String,
    pub ros2_type: String,
    pub payload: T,
}

/// Returns the canonical ROS 2 joint name for a 12-DOF quadruped actuator.
pub const fn joint_id_to_name(id: JointId) -> &'static str {
    match (id.leg, id.role) {
        (LegId::FrontLeft, JointRole::HipAbduction) => "fl_hip",
        (LegId::FrontLeft, JointRole::Thigh) => "fl_thigh",
        (LegId::FrontLeft, JointRole::Calf) => "fl_calf",
        (LegId::FrontRight, JointRole::HipAbduction) => "fr_hip",
        (LegId::FrontRight, JointRole::Thigh) => "fr_thigh",
        (LegId::FrontRight, JointRole::Calf) => "fr_calf",
        (LegId::RearLeft, JointRole::HipAbduction) => "rl_hip",
        (LegId::RearLeft, JointRole::Thigh) => "rl_thigh",
        (LegId::RearLeft, JointRole::Calf) => "rl_calf",
        (LegId::RearRight, JointRole::HipAbduction) => "rr_hip",
        (LegId::RearRight, JointRole::Thigh) => "rr_thigh",
        (LegId::RearRight, JointRole::Calf) => "rr_calf",
    }
}

/// Resolves a canonical ROS 2 joint name back into a [`JointId`].
pub fn joint_name_to_id(name: &str) -> Option<JointId> {
    let (leg, role) = match name {
        "fl_hip" => (LegId::FrontLeft, JointRole::HipAbduction),
        "fl_thigh" => (LegId::FrontLeft, JointRole::Thigh),
        "fl_calf" => (LegId::FrontLeft, JointRole::Calf),
        "fr_hip" => (LegId::FrontRight, JointRole::HipAbduction),
        "fr_thigh" => (LegId::FrontRight, JointRole::Thigh),
        "fr_calf" => (LegId::FrontRight, JointRole::Calf),
        "rl_hip" => (LegId::RearLeft, JointRole::HipAbduction),
        "rl_thigh" => (LegId::RearLeft, JointRole::Thigh),
        "rl_calf" => (LegId::RearLeft, JointRole::Calf),
        "rr_hip" => (LegId::RearRight, JointRole::HipAbduction),
        "rr_thigh" => (LegId::RearRight, JointRole::Thigh),
        "rr_calf" => (LegId::RearRight, JointRole::Calf),
        _ => return None,
    };
    Some(JointId::new(leg, role))
}

/// ROS 2 `geometry_msgs/msg/Twist`.
#[derive(Copy, Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct RosTwistMsg {
    pub linear: RosVector3,
    pub angular: RosVector3,
}

impl RosTwistMsg {
    pub fn from_core(twist: Twist) -> Self {
        Self {
            linear: RosVector3 {
                x: twist.linear_x.as_f64(),
                y: twist.linear_y.as_f64(),
                z: 0.0,
            },
            angular: RosVector3 {
                x: 0.0,
                y: 0.0,
                z: twist.angular_z.as_f64(),
            },
        }
    }

    pub fn to_core(&self) -> Result<Twist, BridgeCodecError> {
        Ok(Twist::new(
            MetersPerSecond(ensure_finite(self.linear.x, "twist.linear.x")?),
            MetersPerSecond(ensure_finite(self.linear.y, "twist.linear.y")?),
            RadiansPerSecond(ensure_finite(self.angular.z, "twist.angular.z")?),
        ))
    }
}

/// ROS 2 `geometry_msgs/msg/Pose`.
#[derive(Copy, Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct RosPose {
    pub position: RosPoint,
    pub orientation: RosQuaternion,
}

/// ROS 2 `nav_msgs/msg/Odometry`.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct RosOdometryMsg {
    pub header: RosHeader,
    pub child_frame_id: String,
    pub pose: RosPose,
    pub twist: RosTwistMsg,
}

impl RosOdometryMsg {
    pub fn from_core(
        timestamp: TimestampNs,
        frame_id: &str,
        child_frame_id: &str,
        pose: Pose3D,
        twist: Twist,
    ) -> Self {
        Self {
            header: RosHeader::new(timestamp, frame_id),
            child_frame_id: child_frame_id.to_string(),
            pose: RosPose {
                position: RosPoint::from(pose.position),
                orientation: RosQuaternion::from_rpy(pose.orientation),
            },
            twist: RosTwistMsg::from_core(twist),
        }
    }

    pub fn to_core(&self) -> Result<(TimestampNs, Pose3D, Twist), BridgeCodecError> {
        let timestamp = self.header.stamp.to_timestamp_ns();
        let position = self.pose.position.to_vec3("odom.pose.position")?;
        let orientation = self.pose.orientation.to_rpy()?;
        let twist = self.twist.to_core()?;
        Ok((timestamp, Pose3D::new(position, orientation), twist))
    }
}

/// ROS 2 `sensor_msgs/msg/LaserScan`.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct RosLaserScanMsg {
    pub header: RosHeader,
    pub angle_min: f64,
    pub angle_max: f64,
    pub angle_increment: f64,
    pub range_min: f64,
    pub range_max: f64,
    pub ranges: Vec<f32>,
}

impl RosLaserScanMsg {
    pub fn from_core(scan: &LaserScan, frame_id: &str) -> Self {
        let count = scan.len();
        let angle_max = if count > 1 {
            scan.angle_min.as_f64() + scan.angle_increment.as_f64() * ((count - 1) as f64)
        } else {
            scan.angle_min.as_f64()
        };
        Self {
            header: RosHeader::new(scan.timestamp, frame_id),
            angle_min: scan.angle_min.as_f64(),
            angle_max,
            angle_increment: scan.angle_increment.as_f64(),
            range_min: scan.range_min.as_f64(),
            range_max: scan.range_max.as_f64(),
            ranges: scan.ranges().to_vec(),
        }
    }

    pub fn to_core(&self) -> Result<LaserScan, BridgeCodecError> {
        if self.ranges.len() > MAX_LASER_RAYS {
            return Err(BridgeCodecError::TooManyLaserRays {
                count: self.ranges.len(),
                max: MAX_LASER_RAYS,
            });
        }
        let angle_min = ensure_finite(self.angle_min, "scan.angle_min")?;
        let angle_increment = ensure_finite(self.angle_increment, "scan.angle_increment")?;
        let range_min = ensure_finite(self.range_min, "scan.range_min")?;
        let range_max = ensure_finite(self.range_max, "scan.range_max")?;
        let _ = ensure_finite(self.angle_max, "scan.angle_max")?;

        let mut scan = LaserScan::new(
            self.header.stamp.to_timestamp_ns(),
            Radians(angle_min),
            Radians(angle_increment),
            Meters(range_min),
            Meters(range_max),
        );
        for &range in &self.ranges {
            if !scan.push_range(range) {
                return Err(BridgeCodecError::TooManyLaserRays {
                    count: self.ranges.len(),
                    max: MAX_LASER_RAYS,
                });
            }
        }
        Ok(scan)
    }
}

/// ROS 2 `sensor_msgs/msg/Imu`.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct RosImuMsg {
    pub header: RosHeader,
    pub orientation: RosQuaternion,
    pub angular_velocity: RosVector3,
    pub linear_acceleration: RosVector3,
}

impl RosImuMsg {
    pub fn from_core(sample: &ImuSample, frame_id: &str) -> Self {
        Self {
            header: RosHeader::new(sample.timestamp, frame_id),
            orientation: RosQuaternion::from_rpy(sample.orientation),
            angular_velocity: RosVector3::from(sample.gyro),
            linear_acceleration: RosVector3::from(sample.accel),
        }
    }

    pub fn to_core(&self) -> Result<ImuSample, BridgeCodecError> {
        Ok(ImuSample {
            timestamp: self.header.stamp.to_timestamp_ns(),
            accel: self
                .linear_acceleration
                .to_vec3("imu.linear_acceleration")?,
            gyro: self.angular_velocity.to_vec3("imu.angular_velocity")?,
            orientation: self.orientation.to_rpy()?,
        })
    }
}

/// ROS 2 `sensor_msgs/msg/JointState`.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct RosJointStateMsg {
    pub header: RosHeader,
    pub name: Vec<String>,
    pub position: Vec<f64>,
    pub velocity: Vec<f64>,
    pub effort: Vec<f64>,
}

impl RosJointStateMsg {
    pub fn from_core(state: &QuadrupedState, frame_id: &str) -> Self {
        let mut name = Vec::with_capacity(NUM_QUADRUPED_JOINTS);
        let mut position = Vec::with_capacity(NUM_QUADRUPED_JOINTS);
        let mut velocity = Vec::with_capacity(NUM_QUADRUPED_JOINTS);
        let mut effort = Vec::with_capacity(NUM_QUADRUPED_JOINTS);

        for joint in &state.joints {
            name.push(joint_id_to_name(joint.id).to_string());
            position.push(joint.position.as_f64());
            velocity.push(joint.velocity.as_f64());
            effort.push(joint.torque.as_f64());
        }

        Self {
            header: RosHeader::new(state.timestamp, frame_id),
            name,
            position,
            velocity,
            effort,
        }
    }

    pub fn to_core(&self) -> Result<QuadrupedState, BridgeCodecError> {
        for count in [
            self.name.len(),
            self.position.len(),
            self.velocity.len(),
            self.effort.len(),
        ] {
            if count != NUM_QUADRUPED_JOINTS {
                return Err(BridgeCodecError::InvalidJointCount {
                    count,
                    expected: NUM_QUADRUPED_JOINTS,
                });
            }
        }

        let mut joints: [JointState; NUM_QUADRUPED_JOINTS] = core::array::from_fn(|idx| {
            let id = JointId::from_motor_index(idx as u8)
                .unwrap_or(JointId::new(LegId::FrontLeft, JointRole::HipAbduction));
            JointState::zeroed(id)
        });
        let mut seen = [false; NUM_QUADRUPED_JOINTS];

        for (((joint_name, &pos), &vel), &eff) in self
            .name
            .iter()
            .zip(self.position.iter())
            .zip(self.velocity.iter())
            .zip(self.effort.iter())
        {
            let id = joint_name_to_id(joint_name)
                .ok_or_else(|| BridgeCodecError::UnknownJointName(joint_name.clone()))?;
            let motor_idx = id.motor_index() as usize;

            if let Some(flag) = seen.get_mut(motor_idx) {
                if *flag {
                    return Err(BridgeCodecError::DuplicateJointName(joint_name.clone()));
                }
                *flag = true;
            }

            let state = JointState {
                id,
                position: Radians(ensure_finite(pos, "joint_states.position")?),
                velocity: RadiansPerSecond(ensure_finite(vel, "joint_states.velocity")?),
                torque: NewtonMeters(ensure_finite(eff, "joint_states.effort")?),
                temperature_c: 25.0,
            };
            if let Some(slot) = joints.get_mut(motor_idx) {
                *slot = state;
            }
        }

        let contacts: [FootContact; NUM_LEGS] = core::array::from_fn(|idx| {
            let leg = LegId::ALL.get(idx).copied().unwrap_or(LegId::FrontLeft);
            FootContact {
                leg,
                in_contact: false,
                normal_force_n: 0.0,
            }
        });

        Ok(QuadrupedState {
            timestamp: self.header.stamp.to_timestamp_ns(),
            joints,
            contacts,
        })
    }
}

/// ROS 2-compatible safety state message (`rustrbo_msgs/msg/SafetyState`).
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct RosSafetyStateMsg {
    pub header: RosHeader,
    pub state: SafetyState,
    pub active_fault: Option<FaultKind>,
    pub allows_motion: bool,
    pub is_safe_stop: bool,
}

impl RosSafetyStateMsg {
    pub fn from_core(status: HealthStatus, frame_id: &str) -> Self {
        Self {
            header: RosHeader::new(status.last_update, frame_id),
            state: status.state,
            active_fault: status.active_fault,
            allows_motion: status.state.allows_motion(),
            is_safe_stop: status.state.is_safe_stop(),
        }
    }

    pub fn to_core(&self) -> HealthStatus {
        HealthStatus::new(
            self.state,
            self.active_fault,
            self.header.stamp.to_timestamp_ns(),
        )
    }
}

/// Serializes any bridge payload to compact JSON bytes.
pub fn encode_json<T: Serialize>(value: &T) -> Result<Vec<u8>, BridgeCodecError> {
    Ok(serde_json::to_vec(value)?)
}

/// Deserializes any bridge payload from JSON bytes.
pub fn decode_json<T: DeserializeOwned>(bytes: &[u8]) -> Result<T, BridgeCodecError> {
    Ok(serde_json::from_slice(bytes)?)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample_quadruped_state() -> QuadrupedState {
        let joints = core::array::from_fn(|idx| {
            let id = JointId::from_motor_index(idx as u8).expect("valid index");
            JointState {
                id,
                position: Radians(0.0625 * (idx as f64) - 0.25),
                velocity: RadiansPerSecond(0.125 * (idx as f64)),
                torque: NewtonMeters(0.5 * (idx as f64) - 1.5),
                temperature_c: 25.0,
            }
        });
        let contacts = core::array::from_fn(|idx| FootContact {
            leg: LegId::ALL[idx],
            in_contact: false,
            normal_force_n: 0.0,
        });
        QuadrupedState {
            timestamp: TimestampNs::new(12_345_678_900),
            joints,
            contacts,
        }
    }

    #[test]
    fn ros_time_and_quaternion_round_trip() {
        let ts = TimestampNs::new(9_876_543_210);
        let ros_t = RosTime::from_timestamp_ns(ts);
        assert_eq!(ros_t.sec, 9);
        assert_eq!(ros_t.nanosec, 876_543_210);
        assert_eq!(ros_t.to_timestamp_ns(), ts);

        let rpy = OrientationRpy::new(Radians(0.15), Radians(-0.22), Radians(1.1));
        let q = RosQuaternion::from_rpy(rpy);
        let back = q.to_rpy().expect("valid quat");
        assert!((back.roll.as_f64() - rpy.roll.as_f64()).abs() < 1e-9);
        assert!((back.pitch.as_f64() - rpy.pitch.as_f64()).abs() < 1e-9);
        assert!((back.yaw.as_f64() - rpy.yaw.as_f64()).abs() < 1e-9);
    }

    #[test]
    fn all_six_ros_messages_round_trip_json() {
        // 1. Twist
        let twist = Twist::new(
            MetersPerSecond(0.75),
            MetersPerSecond(-0.125),
            RadiansPerSecond(0.5),
        );
        let twist_bytes = encode_json(&RosTwistMsg::from_core(twist)).expect("encode twist");
        let twist_back: RosTwistMsg = decode_json(&twist_bytes).expect("decode twist");
        assert_eq!(twist_back.to_core().expect("twist to core"), twist);

        // 2. Odometry
        let ts = TimestampNs::new(5_000_000_125);
        let pose = Pose3D::new(
            Vec3::new(1.25, -2.5, 0.25),
            OrientationRpy::new(Radians(0.05), Radians(-0.1), Radians(0.6)),
        );
        let odom_msg = RosOdometryMsg::from_core(ts, "odom", "base_link", pose, twist);
        let odom_bytes = encode_json(&odom_msg).expect("encode odom");
        let odom_back: RosOdometryMsg = decode_json(&odom_bytes).expect("decode odom");
        let (ts_b, pose_b, twist_b) = odom_back.to_core().expect("odom to core");
        assert_eq!(ts_b, ts);
        assert_eq!(pose_b.position, pose.position);
        assert!((pose_b.orientation.roll.as_f64() - pose.orientation.roll.as_f64()).abs() < 1e-9);
        assert!((pose_b.orientation.pitch.as_f64() - pose.orientation.pitch.as_f64()).abs() < 1e-9);
        assert!((pose_b.orientation.yaw.as_f64() - pose.orientation.yaw.as_f64()).abs() < 1e-9);
        assert_eq!(twist_b, twist);

        // 3. LaserScan
        let mut scan = LaserScan::new(
            ts,
            Radians(-1.5),
            Radians(0.0625),
            Meters(0.125),
            Meters(12.0),
        );
        scan.push_range(1.5);
        scan.push_range(2.25);
        scan.push_range(3.75);
        let scan_bytes =
            encode_json(&RosLaserScanMsg::from_core(&scan, "laser_frame")).expect("encode scan");
        let scan_back: RosLaserScanMsg = decode_json(&scan_bytes).expect("decode scan");
        assert_eq!(scan_back.to_core().expect("scan to core"), scan);

        // 4. IMU
        let imu = ImuSample {
            timestamp: ts,
            accel: Vec3::new(0.125, -0.25, 9.81),
            gyro: Vec3::new(0.01, -0.02, 0.03),
            orientation: OrientationRpy::new(Radians(0.02), Radians(-0.04), Radians(0.8)),
        };
        let imu_bytes = encode_json(&RosImuMsg::from_core(&imu, "imu_link")).expect("encode imu");
        let imu_back: RosImuMsg = decode_json(&imu_bytes).expect("decode imu");
        let imu_core = imu_back.to_core().expect("imu to core");
        assert_eq!(imu_core.timestamp, imu.timestamp);
        assert_eq!(imu_core.accel, imu.accel);
        assert_eq!(imu_core.gyro, imu.gyro);
        assert!((imu_core.orientation.yaw.as_f64() - imu.orientation.yaw.as_f64()).abs() < 1e-9);

        // 5. JointStates (shuffled order re-indexed into canonical motor_index order)
        let quad = sample_quadruped_state();
        let mut js_msg = RosJointStateMsg::from_core(&quad, "base_link");
        js_msg.name.reverse();
        js_msg.position.reverse();
        js_msg.velocity.reverse();
        js_msg.effort.reverse();
        let js_bytes = encode_json(&js_msg).expect("encode joint_states");
        let js_back: RosJointStateMsg = decode_json(&js_bytes).expect("decode joint_states");
        assert_eq!(js_back.to_core().expect("joint_states to core"), quad);

        // 6. SafetyState
        let health = HealthStatus::new(SafetyState::Fault, Some(FaultKind::SensorTimeout), ts);
        let safety_bytes =
            encode_json(&RosSafetyStateMsg::from_core(health, "base_link")).expect("encode safety");
        let safety_back: RosSafetyStateMsg = decode_json(&safety_bytes).expect("decode safety");
        assert!(!safety_back.allows_motion);
        assert!(safety_back.is_safe_stop);
        assert_eq!(safety_back.to_core(), health);
    }

    #[test]
    fn codec_rejects_invalid_inputs() {
        let too_many = RosLaserScanMsg {
            header: RosHeader::new(TimestampNs::ZERO, "laser_frame"),
            angle_min: 0.0,
            angle_max: core::f64::consts::TAU,
            angle_increment: 0.01,
            range_min: 0.1,
            range_max: 10.0,
            ranges: vec![1.0; MAX_LASER_RAYS + 1],
        };
        assert!(matches!(
            too_many.to_core(),
            Err(BridgeCodecError::TooManyLaserRays { .. })
        ));

        let nan_twist = RosTwistMsg {
            linear: RosVector3 {
                x: f64::NAN,
                y: 0.0,
                z: 0.0,
            },
            angular: RosVector3::default(),
        };
        assert!(matches!(
            nan_twist.to_core(),
            Err(BridgeCodecError::NonFiniteValue(_))
        ));

        let bad_count = RosJointStateMsg::default();
        assert!(matches!(
            bad_count.to_core(),
            Err(BridgeCodecError::InvalidJointCount { .. })
        ));

        let quad = sample_quadruped_state();
        let mut unknown = RosJointStateMsg::from_core(&quad, "base_link");
        unknown.name[0] = "invalid_joint".to_string();
        assert!(matches!(
            unknown.to_core(),
            Err(BridgeCodecError::UnknownJointName(_))
        ));

        let mut dup = RosJointStateMsg::from_core(&quad, "base_link");
        dup.name[1] = dup.name[0].clone();
        assert!(matches!(
            dup.to_core(),
            Err(BridgeCodecError::DuplicateJointName(_))
        ));

        let malformed = decode_json::<RosTwistMsg>(b"{not valid json");
        assert!(matches!(malformed, Err(BridgeCodecError::Json(_))));
    }
}
