//! Canonical Zenoh / ROS 2 topic names and key-expression helpers.

use serde::{Deserialize, Serialize};

pub const TOPIC_CMD_VEL: &str = "/rt/cmd_vel";
pub const TOPIC_ODOM: &str = "/rt/odom";
pub const TOPIC_SCAN: &str = "/rt/scan";
pub const TOPIC_IMU: &str = "/rt/imu";
pub const TOPIC_JOINT_STATES: &str = "/rt/joint_states";
pub const TOPIC_SAFETY_STATE: &str = "/rt/safety/state";

/// Canonical interoperability topics bridged between RustRbo and Zenoh / ROS 2.
#[derive(Copy, Clone, Debug, Eq, PartialEq, Hash, Serialize, Deserialize)]
pub enum BridgeTopic {
    CmdVel,
    Odom,
    Scan,
    Imu,
    JointStates,
    SafetyState,
}

impl BridgeTopic {
    /// Complete ordered list of canonical bridge topics.
    pub const ALL: [Self; 6] = [
        Self::CmdVel,
        Self::Odom,
        Self::Scan,
        Self::Imu,
        Self::JointStates,
        Self::SafetyState,
    ];

    /// Canonical ROS 2 / Zenoh topic path without namespace prefix.
    #[inline]
    pub const fn canonical_topic(self) -> &'static str {
        match self {
            Self::CmdVel => TOPIC_CMD_VEL,
            Self::Odom => TOPIC_ODOM,
            Self::Scan => TOPIC_SCAN,
            Self::Imu => TOPIC_IMU,
            Self::JointStates => TOPIC_JOINT_STATES,
            Self::SafetyState => TOPIC_SAFETY_STATE,
        }
    }

    /// Standard ROS 2 interface type name associated with this topic.
    #[inline]
    pub const fn ros2_type_name(self) -> &'static str {
        match self {
            Self::CmdVel => "geometry_msgs/msg/Twist",
            Self::Odom => "nav_msgs/msg/Odometry",
            Self::Scan => "sensor_msgs/msg/LaserScan",
            Self::Imu => "sensor_msgs/msg/Imu",
            Self::JointStates => "sensor_msgs/msg/JointState",
            Self::SafetyState => "rustrbo_msgs/msg/SafetyState",
        }
    }

    /// Builds a normalized Zenoh/ROS 2 key expression with an optional namespace prefix.
    pub fn key_expr(self, namespace: &str) -> String {
        let trimmed = namespace.trim_matches('/');
        if trimmed.is_empty() {
            self.canonical_topic().to_string()
        } else {
            format!("/{trimmed}{}", self.canonical_topic())
        }
    }

    /// Parses a canonical or namespaced topic path back into a [`BridgeTopic`].
    pub fn parse_topic(path: &str) -> Option<Self> {
        let normalized = path.trim_end_matches('/');
        for topic in Self::ALL {
            let canonical = topic.canonical_topic();
            if normalized == canonical || normalized.ends_with(canonical) {
                return Some(topic);
            }
        }
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn canonical_topics_and_types_are_consistent() {
        assert_eq!(BridgeTopic::ALL.len(), 6);
        assert_eq!(BridgeTopic::CmdVel.canonical_topic(), "/rt/cmd_vel");
        assert_eq!(BridgeTopic::Odom.canonical_topic(), "/rt/odom");
        assert_eq!(BridgeTopic::Scan.canonical_topic(), "/rt/scan");
        assert_eq!(BridgeTopic::Imu.canonical_topic(), "/rt/imu");
        assert_eq!(
            BridgeTopic::JointStates.canonical_topic(),
            "/rt/joint_states"
        );
        assert_eq!(
            BridgeTopic::SafetyState.canonical_topic(),
            "/rt/safety/state"
        );

        assert_eq!(
            BridgeTopic::CmdVel.ros2_type_name(),
            "geometry_msgs/msg/Twist"
        );
        assert_eq!(BridgeTopic::Odom.ros2_type_name(), "nav_msgs/msg/Odometry");
        assert_eq!(
            BridgeTopic::Scan.ros2_type_name(),
            "sensor_msgs/msg/LaserScan"
        );
        assert_eq!(BridgeTopic::Imu.ros2_type_name(), "sensor_msgs/msg/Imu");
        assert_eq!(
            BridgeTopic::JointStates.ros2_type_name(),
            "sensor_msgs/msg/JointState"
        );
        assert_eq!(
            BridgeTopic::SafetyState.ros2_type_name(),
            "rustrbo_msgs/msg/SafetyState"
        );
    }

    #[test]
    fn key_expr_and_parse_handle_namespaces() {
        assert_eq!(BridgeTopic::CmdVel.key_expr(""), "/rt/cmd_vel");
        assert_eq!(BridgeTopic::CmdVel.key_expr("///"), "/rt/cmd_vel");
        assert_eq!(BridgeTopic::Odom.key_expr("robot1"), "/robot1/rt/odom");
        assert_eq!(
            BridgeTopic::SafetyState.key_expr("/fleet/dog_02/"),
            "/fleet/dog_02/rt/safety/state"
        );

        for topic in BridgeTopic::ALL {
            let key = topic.key_expr("rover_01");
            assert_eq!(
                BridgeTopic::parse_topic(topic.canonical_topic()),
                Some(topic)
            );
            assert_eq!(BridgeTopic::parse_topic(&key), Some(topic));
            assert_eq!(BridgeTopic::parse_topic(&format!("{key}/")), Some(topic));
        }

        assert_eq!(BridgeTopic::parse_topic("/rt/unknown"), None);
        assert_eq!(BridgeTopic::parse_topic(""), None);
    }
}
