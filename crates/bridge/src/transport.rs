//! Transport abstraction, in-process loopback backend, optional Zenoh hook, and typed `BridgeNode`.

use crate::codec::{
    BridgeCodecError, RosEnvelope, RosImuMsg, RosJointStateMsg, RosLaserScanMsg, RosOdometryMsg,
    RosSafetyStateMsg, RosTwistMsg, decode_json, encode_json,
};
use crate::topics::BridgeTopic;
use rustrbo_core::prelude::{
    HealthStatus, ImuSample, LaserScan, Pose3D, QuadrupedState, TimestampNs, Twist,
};
use serde::{Deserialize, Serialize};
use std::collections::{HashMap, VecDeque};
use thiserror::Error;

/// Errors returned by bridge transports and typed pub/sub operations.
#[derive(Debug, Error)]
pub enum BridgeError {
    #[error(transparent)]
    Codec(#[from] BridgeCodecError),
    #[error("topic `{0}` is not subscribed")]
    NotSubscribed(String),
    #[error("queue full for topic `{topic}` (capacity {capacity})")]
    QueueFull { topic: String, capacity: usize },
    #[error("bridge transport not ready: {0}")]
    NotReady(&'static str),
}

/// Raw message frame delivered over a [`PubSubTransport`].
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct BridgeMessage {
    pub topic: String,
    pub payload: Vec<u8>,
}

/// Backpressure policy for bounded subscriber queues in [`LoopbackTransport`].
#[derive(Copy, Clone, Debug, Default, Eq, PartialEq, Serialize, Deserialize)]
pub enum QueuePolicy {
    #[default]
    DropOldest,
    RejectWhenFull,
}

/// Hardware- and middleware-independent pub/sub transport contract.
pub trait PubSubTransport {
    fn publish(&mut self, topic: &str, payload: &[u8]) -> Result<(), BridgeError>;
    fn subscribe(&mut self, topic: &str) -> Result<(), BridgeError>;
    fn unsubscribe(&mut self, topic: &str) -> Result<(), BridgeError>;
    fn poll_next(&mut self, topic: &str) -> Result<Option<BridgeMessage>, BridgeError>;
    fn is_connected(&self) -> bool;
}

/// In-process FIFO loopback transport for testing, replay, and local composition.
pub struct LoopbackTransport {
    subscriptions: HashMap<String, VecDeque<BridgeMessage>>,
    max_queue_per_topic: usize,
    policy: QueuePolicy,
    published_count: u64,
    dropped_count: u64,
}

impl Default for LoopbackTransport {
    fn default() -> Self {
        Self::new(64)
    }
}

impl LoopbackTransport {
    pub fn new(max_queue_per_topic: usize) -> Self {
        Self::with_policy(max_queue_per_topic, QueuePolicy::DropOldest)
    }

    pub fn with_policy(max_queue_per_topic: usize, policy: QueuePolicy) -> Self {
        Self {
            subscriptions: HashMap::new(),
            max_queue_per_topic: max_queue_per_topic.max(1),
            policy,
            published_count: 0,
            dropped_count: 0,
        }
    }

    #[inline]
    pub const fn published_count(&self) -> u64 {
        self.published_count
    }

    #[inline]
    pub const fn dropped_count(&self) -> u64 {
        self.dropped_count
    }

    #[inline]
    pub fn pending_len(&self, topic: &str) -> usize {
        self.subscriptions.get(topic).map_or(0, VecDeque::len)
    }
}

impl PubSubTransport for LoopbackTransport {
    fn publish(&mut self, topic: &str, payload: &[u8]) -> Result<(), BridgeError> {
        self.published_count = self.published_count.saturating_add(1);
        if let Some(queue) = self.subscriptions.get_mut(topic) {
            if queue.len() >= self.max_queue_per_topic {
                match self.policy {
                    QueuePolicy::DropOldest => {
                        let _ = queue.pop_front();
                        self.dropped_count = self.dropped_count.saturating_add(1);
                    }
                    QueuePolicy::RejectWhenFull => {
                        return Err(BridgeError::QueueFull {
                            topic: topic.to_string(),
                            capacity: self.max_queue_per_topic,
                        });
                    }
                }
            }
            queue.push_back(BridgeMessage {
                topic: topic.to_string(),
                payload: payload.to_vec(),
            });
        }
        Ok(())
    }

    fn subscribe(&mut self, topic: &str) -> Result<(), BridgeError> {
        self.subscriptions.entry(topic.to_string()).or_default();
        Ok(())
    }

    fn unsubscribe(&mut self, topic: &str) -> Result<(), BridgeError> {
        let _ = self.subscriptions.remove(topic);
        Ok(())
    }

    fn poll_next(&mut self, topic: &str) -> Result<Option<BridgeMessage>, BridgeError> {
        match self.subscriptions.get_mut(topic) {
            Some(queue) => Ok(queue.pop_front()),
            None => Err(BridgeError::NotSubscribed(topic.to_string())),
        }
    }

    fn is_connected(&self) -> bool {
        true
    }
}

/// Configuration for Zenoh / ROS 2 bridge sessions and TF frame IDs.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct ZenohBridgeConfig {
    pub namespace: String,
    pub mode: String,
    pub connect_endpoints: Vec<String>,
    pub frame_id_odom: String,
    pub frame_id_base: String,
    pub frame_id_lidar: String,
    pub frame_id_imu: String,
}

impl Default for ZenohBridgeConfig {
    fn default() -> Self {
        Self {
            namespace: String::new(),
            mode: "peer".to_string(),
            connect_endpoints: Vec::new(),
            frame_id_odom: "odom".to_string(),
            frame_id_base: "base_link".to_string(),
            frame_id_lidar: "laser_frame".to_string(),
            frame_id_imu: "imu_link".to_string(),
        }
    }
}

/// Feature-gated hook for an external Zenoh (`zenoh`) session transport.
///
/// Built without native Zenoh dependencies so offline CI can compile and verify the bridge API.
#[cfg(feature = "zenoh")]
pub struct ZenohTransport {
    config: ZenohBridgeConfig,
    connected: bool,
    subscriptions: Vec<String>,
}

#[cfg(feature = "zenoh")]
impl ZenohTransport {
    pub fn new(config: ZenohBridgeConfig) -> Self {
        Self {
            config,
            connected: false,
            subscriptions: Vec::new(),
        }
    }

    pub fn config(&self) -> &ZenohBridgeConfig {
        &self.config
    }

    pub fn connect(&mut self) -> Result<(), BridgeError> {
        Err(BridgeError::NotReady(
            "zenoh session hook requires external zenoh runtime wiring",
        ))
    }
}

#[cfg(feature = "zenoh")]
impl PubSubTransport for ZenohTransport {
    fn publish(&mut self, _topic: &str, _payload: &[u8]) -> Result<(), BridgeError> {
        if !self.connected {
            return Err(BridgeError::NotReady("zenoh transport is not connected"));
        }
        Err(BridgeError::NotReady(
            "zenoh publish hook requires external zenoh session wiring",
        ))
    }

    fn subscribe(&mut self, topic: &str) -> Result<(), BridgeError> {
        if !self.subscriptions.iter().any(|existing| existing == topic) {
            self.subscriptions.push(topic.to_string());
        }
        Ok(())
    }

    fn unsubscribe(&mut self, topic: &str) -> Result<(), BridgeError> {
        self.subscriptions.retain(|existing| existing != topic);
        Ok(())
    }

    fn poll_next(&mut self, topic: &str) -> Result<Option<BridgeMessage>, BridgeError> {
        if !self.connected {
            return Err(BridgeError::NotReady("zenoh transport is not connected"));
        }
        if !self.subscriptions.iter().any(|existing| existing == topic) {
            return Err(BridgeError::NotSubscribed(topic.to_string()));
        }
        Ok(None)
    }

    fn is_connected(&self) -> bool {
        self.connected
    }
}

/// High-level typed facade mapping `rustrbo-core` messages onto canonical Zenoh / ROS 2 topics.
pub struct BridgeNode<T: PubSubTransport> {
    transport: T,
    config: ZenohBridgeConfig,
}

impl<T: PubSubTransport> BridgeNode<T> {
    pub fn new(transport: T, config: ZenohBridgeConfig) -> Self {
        Self { transport, config }
    }

    pub fn with_default_config(transport: T) -> Self {
        Self::new(transport, ZenohBridgeConfig::default())
    }

    pub fn transport(&self) -> &T {
        &self.transport
    }

    pub fn transport_mut(&mut self) -> &mut T {
        &mut self.transport
    }

    pub fn config(&self) -> &ZenohBridgeConfig {
        &self.config
    }

    pub fn topic_key(&self, topic: BridgeTopic) -> String {
        topic.key_expr(&self.config.namespace)
    }

    pub fn subscribe_topic(&mut self, topic: BridgeTopic) -> Result<(), BridgeError> {
        let key = self.topic_key(topic);
        self.transport.subscribe(&key)
    }

    pub fn unsubscribe_topic(&mut self, topic: BridgeTopic) -> Result<(), BridgeError> {
        let key = self.topic_key(topic);
        self.transport.unsubscribe(&key)
    }

    /// Publishes any payload wrapped in a metadata-bearing [`RosEnvelope`].
    pub fn publish_envelope<P: Serialize>(
        &mut self,
        topic: BridgeTopic,
        payload: P,
    ) -> Result<(), BridgeError> {
        let key = self.topic_key(topic);
        let envelope = RosEnvelope {
            topic: key.clone(),
            ros2_type: topic.ros2_type_name().to_string(),
            payload,
        };
        let bytes = encode_json(&envelope)?;
        self.transport.publish(&key, &bytes)
    }

    pub fn publish_cmd_vel(&mut self, twist: Twist) -> Result<(), BridgeError> {
        let key = self.topic_key(BridgeTopic::CmdVel);
        let bytes = encode_json(&RosTwistMsg::from_core(twist))?;
        self.transport.publish(&key, &bytes)
    }

    pub fn poll_cmd_vel(&mut self) -> Result<Option<Twist>, BridgeError> {
        let key = self.topic_key(BridgeTopic::CmdVel);
        match self.transport.poll_next(&key)? {
            Some(msg) => {
                let parsed: RosTwistMsg = decode_json(&msg.payload)?;
                Ok(Some(parsed.to_core()?))
            }
            None => Ok(None),
        }
    }

    pub fn publish_odom(
        &mut self,
        timestamp: TimestampNs,
        pose: Pose3D,
        twist: Twist,
    ) -> Result<(), BridgeError> {
        let key = self.topic_key(BridgeTopic::Odom);
        let msg = RosOdometryMsg::from_core(
            timestamp,
            &self.config.frame_id_odom,
            &self.config.frame_id_base,
            pose,
            twist,
        );
        let bytes = encode_json(&msg)?;
        self.transport.publish(&key, &bytes)
    }

    pub fn poll_odom(&mut self) -> Result<Option<(TimestampNs, Pose3D, Twist)>, BridgeError> {
        let key = self.topic_key(BridgeTopic::Odom);
        match self.transport.poll_next(&key)? {
            Some(msg) => {
                let parsed: RosOdometryMsg = decode_json(&msg.payload)?;
                Ok(Some(parsed.to_core()?))
            }
            None => Ok(None),
        }
    }

    pub fn publish_scan(&mut self, scan: &LaserScan) -> Result<(), BridgeError> {
        let key = self.topic_key(BridgeTopic::Scan);
        let msg = RosLaserScanMsg::from_core(scan, &self.config.frame_id_lidar);
        let bytes = encode_json(&msg)?;
        self.transport.publish(&key, &bytes)
    }

    pub fn poll_scan(&mut self) -> Result<Option<LaserScan>, BridgeError> {
        let key = self.topic_key(BridgeTopic::Scan);
        match self.transport.poll_next(&key)? {
            Some(msg) => {
                let parsed: RosLaserScanMsg = decode_json(&msg.payload)?;
                Ok(Some(parsed.to_core()?))
            }
            None => Ok(None),
        }
    }

    pub fn publish_imu(&mut self, sample: &ImuSample) -> Result<(), BridgeError> {
        let key = self.topic_key(BridgeTopic::Imu);
        let msg = RosImuMsg::from_core(sample, &self.config.frame_id_imu);
        let bytes = encode_json(&msg)?;
        self.transport.publish(&key, &bytes)
    }

    pub fn poll_imu(&mut self) -> Result<Option<ImuSample>, BridgeError> {
        let key = self.topic_key(BridgeTopic::Imu);
        match self.transport.poll_next(&key)? {
            Some(msg) => {
                let parsed: RosImuMsg = decode_json(&msg.payload)?;
                Ok(Some(parsed.to_core()?))
            }
            None => Ok(None),
        }
    }

    pub fn publish_joint_states(&mut self, state: &QuadrupedState) -> Result<(), BridgeError> {
        let key = self.topic_key(BridgeTopic::JointStates);
        let msg = RosJointStateMsg::from_core(state, &self.config.frame_id_base);
        let bytes = encode_json(&msg)?;
        self.transport.publish(&key, &bytes)
    }

    pub fn poll_joint_states(&mut self) -> Result<Option<QuadrupedState>, BridgeError> {
        let key = self.topic_key(BridgeTopic::JointStates);
        match self.transport.poll_next(&key)? {
            Some(msg) => {
                let parsed: RosJointStateMsg = decode_json(&msg.payload)?;
                Ok(Some(parsed.to_core()?))
            }
            None => Ok(None),
        }
    }

    pub fn publish_safety_state(&mut self, status: HealthStatus) -> Result<(), BridgeError> {
        let key = self.topic_key(BridgeTopic::SafetyState);
        let msg = RosSafetyStateMsg::from_core(status, &self.config.frame_id_base);
        let bytes = encode_json(&msg)?;
        self.transport.publish(&key, &bytes)
    }

    pub fn poll_safety_state(&mut self) -> Result<Option<HealthStatus>, BridgeError> {
        let key = self.topic_key(BridgeTopic::SafetyState);
        match self.transport.poll_next(&key)? {
            Some(msg) => {
                let parsed: RosSafetyStateMsg = decode_json(&msg.payload)?;
                Ok(Some(parsed.to_core()))
            }
            None => Ok(None),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use rustrbo_core::prelude::{
        FaultKind, FootContact, JointId, JointState, LegId, Meters, MetersPerSecond, NewtonMeters,
        OrientationRpy, Radians, RadiansPerSecond, SafetyState, Vec3,
    };

    #[test]
    fn loopback_transport_queue_policies() {
        let mut bus = LoopbackTransport::new(2);
        assert!(bus.is_connected());
        assert!(matches!(
            bus.poll_next("/rt/cmd_vel"),
            Err(BridgeError::NotSubscribed(_))
        ));

        bus.subscribe("/rt/cmd_vel").expect("subscribe");
        bus.publish("/rt/cmd_vel", b"m1").expect("pub 1");
        bus.publish("/rt/cmd_vel", b"m2").expect("pub 2");
        bus.publish("/rt/cmd_vel", b"m3").expect("pub 3 evicts m1");

        assert_eq!(bus.published_count(), 3);
        assert_eq!(bus.dropped_count(), 1);
        assert_eq!(bus.pending_len("/rt/cmd_vel"), 2);
        assert_eq!(
            bus.poll_next("/rt/cmd_vel")
                .expect("poll 1")
                .map(|m| m.payload),
            Some(b"m2".to_vec())
        );
        assert_eq!(
            bus.poll_next("/rt/cmd_vel")
                .expect("poll 2")
                .map(|m| m.payload),
            Some(b"m3".to_vec())
        );
        assert_eq!(bus.poll_next("/rt/cmd_vel").expect("poll empty"), None);

        let mut strict = LoopbackTransport::with_policy(1, QueuePolicy::RejectWhenFull);
        strict.subscribe("/rt/odom").expect("sub");
        strict.publish("/rt/odom", b"a").expect("ok");
        assert!(matches!(
            strict.publish("/rt/odom", b"b"),
            Err(BridgeError::QueueFull { capacity: 1, .. })
        ));
    }

    #[test]
    fn bridge_node_round_trips_all_canonical_topics_with_namespace() {
        let config = ZenohBridgeConfig {
            namespace: "rover_01".to_string(),
            ..ZenohBridgeConfig::default()
        };
        let mut node = BridgeNode::new(LoopbackTransport::default(), config);
        for topic in BridgeTopic::ALL {
            node.subscribe_topic(topic).expect("subscribe");
        }
        assert_eq!(node.topic_key(BridgeTopic::CmdVel), "/rover_01/rt/cmd_vel");
        assert_eq!(
            node.topic_key(BridgeTopic::SafetyState),
            "/rover_01/rt/safety/state"
        );

        let ts = TimestampNs::new(2_500_000_000);
        let twist = Twist::new(
            MetersPerSecond(0.5),
            MetersPerSecond(0.0),
            RadiansPerSecond(-0.25),
        );
        node.publish_cmd_vel(twist).expect("pub cmd_vel");
        assert_eq!(node.poll_cmd_vel().expect("poll cmd_vel"), Some(twist));

        let pose = Pose3D::new(
            Vec3::new(3.0, 4.0, 0.5),
            OrientationRpy::new(Radians(0.0), Radians(0.1), Radians(0.75)),
        );
        node.publish_odom(ts, pose, twist).expect("pub odom");
        let (ts_b, pose_b, twist_b) = node.poll_odom().expect("poll odom").expect("some odom");
        assert_eq!(ts_b, ts);
        assert_eq!(pose_b.position, pose.position);
        assert!((pose_b.orientation.yaw.as_f64() - pose.orientation.yaw.as_f64()).abs() < 1e-9);
        assert_eq!(twist_b, twist);

        let mut scan = LaserScan::new(ts, Radians(-1.0), Radians(0.125), Meters(0.1), Meters(10.0));
        scan.push_range(1.25);
        scan.push_range(2.5);
        node.publish_scan(&scan).expect("pub scan");
        assert_eq!(node.poll_scan().expect("poll scan"), Some(scan));

        let imu = ImuSample {
            timestamp: ts,
            accel: Vec3::new(0.0, 0.0, 9.81),
            gyro: Vec3::new(0.01, 0.02, 0.03),
            orientation: OrientationRpy::new(Radians(0.1), Radians(-0.05), Radians(0.5)),
        };
        node.publish_imu(&imu).expect("pub imu");
        let imu_b = node.poll_imu().expect("poll imu").expect("some imu");
        assert_eq!(imu_b.accel, imu.accel);
        assert_eq!(imu_b.gyro, imu.gyro);

        let quad = QuadrupedState {
            timestamp: ts,
            joints: core::array::from_fn(|idx| {
                let id = JointId::from_motor_index(idx as u8).expect("valid idx");
                JointState {
                    id,
                    position: Radians(0.1 * (idx as f64)),
                    velocity: RadiansPerSecond(0.05 * (idx as f64)),
                    torque: NewtonMeters(0.25 * (idx as f64)),
                    temperature_c: 25.0,
                }
            }),
            contacts: core::array::from_fn(|idx| FootContact {
                leg: LegId::ALL[idx],
                in_contact: false,
                normal_force_n: 0.0,
            }),
        };
        node.publish_joint_states(&quad).expect("pub joints");
        assert_eq!(node.poll_joint_states().expect("poll joints"), Some(quad));

        let health = HealthStatus::new(SafetyState::EmergencyStop, Some(FaultKind::LowBattery), ts);
        node.publish_safety_state(health).expect("pub safety");
        assert_eq!(node.poll_safety_state().expect("poll safety"), Some(health));
    }

    #[cfg(feature = "zenoh")]
    #[test]
    fn zenoh_transport_reports_not_ready_until_wired() {
        let mut transport = ZenohTransport::new(ZenohBridgeConfig::default());
        assert!(!transport.is_connected());
        assert_eq!(transport.config().mode, "peer");
        assert!(matches!(transport.connect(), Err(BridgeError::NotReady(_))));
        assert!(matches!(
            transport.publish("/rt/cmd_vel", b"{}"),
            Err(BridgeError::NotReady(_))
        ));
        transport.subscribe("/rt/cmd_vel").expect("track sub");
        assert!(matches!(
            transport.poll_next("/rt/cmd_vel"),
            Err(BridgeError::NotReady(_))
        ));
    }
}
