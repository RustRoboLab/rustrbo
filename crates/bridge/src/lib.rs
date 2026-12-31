//! Zenoh and ROS 2 interoperability bridge for **RustRbo**.
//!
//! Provides canonical `/rt/*` topic mappings, ROS 2-compatible JSON codecs with
//! lossless `rustrbo-core` SI conversions, a transport abstraction with an
//! in-process [`LoopbackTransport`], and an optional `--features zenoh` hook.

#![cfg_attr(
    not(test),
    deny(clippy::unwrap_used, clippy::expect_used, clippy::panic)
)]

pub mod codec;
pub mod topics;
pub mod transport;

pub use codec::{
    BridgeCodecError, RosEnvelope, RosHeader, RosImuMsg, RosJointStateMsg, RosLaserScanMsg,
    RosOdometryMsg, RosPoint, RosPose, RosQuaternion, RosSafetyStateMsg, RosTime, RosTwistMsg,
    RosVector3, decode_json, encode_json, joint_id_to_name, joint_name_to_id,
};
pub use topics::{
    BridgeTopic, TOPIC_CMD_VEL, TOPIC_IMU, TOPIC_JOINT_STATES, TOPIC_ODOM, TOPIC_SAFETY_STATE,
    TOPIC_SCAN,
};
#[cfg(feature = "zenoh")]
pub use transport::ZenohTransport;
pub use transport::{
    BridgeError, BridgeMessage, BridgeNode, LoopbackTransport, PubSubTransport, QueuePolicy,
    ZenohBridgeConfig,
};
