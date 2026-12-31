//! Wheel encoder odometry and quadruped contact-based legged odometry.

use rustrbo_core::geometry::{OrientationRpy, Pose2D, Pose3D, Twist, Vec3, normalize_angle};
use rustrbo_core::locomotion::{LegId, NUM_LEGS, QuadrupedState, WheelOdometry};
use rustrbo_core::traits::CoreError;
use rustrbo_core::units::{Meters, MetersPerSecond, Radians, RadiansPerSecond, TimestampNs};
use serde::{Deserialize, Serialize};

/// Midpoint (RK2) differential-drive wheel odometry integrator.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct WheelOdometryIntegrator {
    track_width: Meters,
    pose: Pose2D,
    twist: Twist,
    last_sample: Option<WheelOdometry>,
}

impl WheelOdometryIntegrator {
    pub const fn new(track_width: Meters) -> Self {
        Self {
            track_width,
            pose: Pose2D::new(Meters::new(0.0), Meters::new(0.0), Radians::new(0.0)),
            twist: Twist::ZERO,
            last_sample: None,
        }
    }

    #[inline]
    pub const fn pose(&self) -> Pose2D {
        self.pose
    }

    #[inline]
    pub const fn twist(&self) -> Twist {
        self.twist
    }

    pub fn reset(&mut self, initial_pose: Pose2D) {
        self.pose = initial_pose;
        self.twist = Twist::ZERO;
        self.last_sample = None;
    }

    /// Integrates a new wheel odometry measurement using midpoint integration.
    pub fn update(&mut self, sample: &WheelOdometry) -> Result<(Pose2D, Twist), CoreError> {
        let track = self.track_width.as_f64();
        if !track.is_finite() || track <= 0.0 {
            return Err(CoreError::OutOfRange);
        }
        if !sample.left_dist.is_finite()
            || !sample.right_dist.is_finite()
            || !sample.left_vel.is_finite()
            || !sample.right_vel.is_finite()
        {
            return Err(CoreError::InvalidInput);
        }

        let prev = match self.last_sample {
            Some(p) => p,
            None => {
                self.last_sample = Some(*sample);
                let v = 0.5 * (sample.left_vel.as_f64() + sample.right_vel.as_f64());
                let w = (sample.right_vel.as_f64() - sample.left_vel.as_f64()) / track;
                self.twist = Twist::new(
                    MetersPerSecond::new(v),
                    MetersPerSecond::new(0.0),
                    RadiansPerSecond::new(w),
                );
                return Ok((self.pose, self.twist));
            }
        };

        let dl = sample.left_dist.as_f64() - prev.left_dist.as_f64();
        let dr = sample.right_dist.as_f64() - prev.right_dist.as_f64();
        let ds = 0.5 * (dl + dr);
        let dtheta = (dr - dl) / track;

        let mid_theta = self.pose.theta.as_f64() + 0.5 * dtheta;
        self.pose.x = Meters::new(self.pose.x.as_f64() + ds * libm::cos(mid_theta));
        self.pose.y = Meters::new(self.pose.y.as_f64() + ds * libm::sin(mid_theta));
        self.pose.theta = normalize_angle(Radians::new(self.pose.theta.as_f64() + dtheta));

        let dt_s = prev.timestamp.elapsed_secs(sample.timestamp).as_f64();
        let (v, w) = if dt_s > 1e-6 {
            (ds / dt_s, dtheta / dt_s)
        } else {
            (
                0.5 * (sample.left_vel.as_f64() + sample.right_vel.as_f64()),
                (sample.right_vel.as_f64() - sample.left_vel.as_f64()) / track,
            )
        };
        self.twist = Twist::new(
            MetersPerSecond::new(v),
            MetersPerSecond::new(0.0),
            RadiansPerSecond::new(w),
        );
        self.last_sample = Some(*sample);
        Ok((self.pose, self.twist))
    }
}

/// Geometric link lengths required for quadruped contact-based forward kinematics.
#[derive(Copy, Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct LegKinematicsParams {
    pub hip_length: Meters,
    pub thigh_length: Meters,
    pub calf_length: Meters,
    pub body_length: Meters,
    pub body_width: Meters,
}

impl Default for LegKinematicsParams {
    fn default() -> Self {
        Self {
            hip_length: Meters::new(0.08),
            thigh_length: Meters::new(0.21),
            calf_length: Meters::new(0.21),
            body_length: Meters::new(0.42),
            body_width: Meters::new(0.22),
        }
    }
}

#[inline]
const fn leg_side_sign(leg: LegId) -> f64 {
    match leg {
        LegId::FrontLeft | LegId::RearLeft => 1.0,
        LegId::FrontRight | LegId::RearRight => -1.0,
    }
}

#[inline]
const fn leg_longitudinal_sign(leg: LegId) -> f64 {
    match leg {
        LegId::FrontLeft | LegId::FrontRight => 1.0,
        LegId::RearLeft | LegId::RearRight => -1.0,
    }
}

/// Contact-based quadruped odometry integrator using 3-DOF forward kinematics.
///
/// Matches the `rustrbo-control` joint sign convention:
/// `x = -L2*sin(q1) - L3*sin(q1+q2)`, `h = L2*cos(q1) + L3*cos(q1+q2)`,
/// `y = L1*cos(q0) + h*sin(q0)`, `z = L1*sin(q0) - h*cos(q0)`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct LeggedOdometryIntegrator {
    params: LegKinematicsParams,
    pose: Pose3D,
    twist: Twist,
    prev_feet_body: [Vec3; NUM_LEGS],
    prev_contacts: [bool; NUM_LEGS],
    last_timestamp: Option<TimestampNs>,
}

impl LeggedOdometryIntegrator {
    pub const fn new(params: LegKinematicsParams) -> Self {
        Self {
            params,
            pose: Pose3D::new(
                Vec3::new(0.0, 0.0, 0.0),
                OrientationRpy::new(Radians::new(0.0), Radians::new(0.0), Radians::new(0.0)),
            ),
            twist: Twist::ZERO,
            prev_feet_body: [Vec3::new(0.0, 0.0, 0.0); NUM_LEGS],
            prev_contacts: [false; NUM_LEGS],
            last_timestamp: None,
        }
    }

    #[inline]
    pub const fn pose(&self) -> Pose3D {
        self.pose
    }

    #[inline]
    pub const fn twist(&self) -> Twist {
        self.twist
    }

    pub fn reset(&mut self, initial_pose: Pose3D) {
        self.pose = initial_pose;
        self.twist = Twist::ZERO;
        self.prev_feet_body = [Vec3::new(0.0, 0.0, 0.0); NUM_LEGS];
        self.prev_contacts = [false; NUM_LEGS];
        self.last_timestamp = None;
    }

    /// Computes foot positions in the robot body frame for all 4 legs.
    fn compute_feet_body(&self, state: &QuadrupedState) -> Result<[Vec3; NUM_LEGS], CoreError> {
        let l2 = self.params.thigh_length.as_f64();
        let l3 = self.params.calf_length.as_f64();
        let half_len = 0.5 * self.params.body_length.as_f64();
        let half_wid = 0.5 * self.params.body_width.as_f64();

        if !l2.is_finite() || !l3.is_finite() || l2 <= 0.0 || l3 <= 0.0 {
            return Err(CoreError::OutOfRange);
        }

        let mut feet = [Vec3::new(0.0, 0.0, 0.0); NUM_LEGS];
        for leg in LegId::ALL {
            let leg_idx = leg.index();
            let base = leg_idx * 3;
            let q0 = state
                .joints
                .get(base)
                .ok_or(CoreError::OutOfRange)?
                .position
                .as_f64();
            let q1 = state
                .joints
                .get(base + 1)
                .ok_or(CoreError::OutOfRange)?
                .position
                .as_f64();
            let q2 = state
                .joints
                .get(base + 2)
                .ok_or(CoreError::OutOfRange)?
                .position
                .as_f64();

            if !q0.is_finite() || !q1.is_finite() || !q2.is_finite() {
                return Err(CoreError::InvalidInput);
            }

            let side = leg_side_sign(leg);
            let lon = leg_longitudinal_sign(leg);
            let l1 = side * self.params.hip_length.as_f64();

            let x_hip = -l2 * libm::sin(q1) - l3 * libm::sin(q1 + q2);
            let h = l2 * libm::cos(q1) + l3 * libm::cos(q1 + q2);
            let y_hip = l1 * libm::cos(q0) + h * libm::sin(q0);
            let z_hip = l1 * libm::sin(q0) - h * libm::cos(q0);

            if let Some(slot) = feet.get_mut(leg_idx) {
                *slot = Vec3::new(x_hip + lon * half_len, y_hip + side * half_wid, z_hip);
            }
        }
        Ok(feet)
    }

    /// Updates legged odometry from joint states, foot contacts, and optional IMU yaw.
    pub fn update(
        &mut self,
        state: &QuadrupedState,
        imu_yaw: Option<Radians>,
    ) -> Result<(Pose3D, Twist), CoreError> {
        let curr_feet = self.compute_feet_body(state)?;
        let mut curr_contacts = [false; NUM_LEGS];
        for leg in LegId::ALL {
            let idx = leg.index();
            let in_contact = state
                .contacts
                .get(idx)
                .map(|c| c.in_contact)
                .unwrap_or(false);
            if let Some(slot) = curr_contacts.get_mut(idx) {
                *slot = in_contact;
            }
        }

        if let Some(yaw) = imu_yaw
            && yaw.is_finite()
        {
            self.pose.orientation.yaw = normalize_angle(yaw);
        }

        let Some(prev_ts) = self.last_timestamp else {
            self.prev_feet_body = curr_feet;
            self.prev_contacts = curr_contacts;
            self.last_timestamp = Some(state.timestamp);
            return Ok((self.pose, self.twist));
        };

        let mut sum_dx = 0.0;
        let mut sum_dy = 0.0;
        let mut disp_count = 0usize;
        let mut sum_z = 0.0;
        let mut contact_count = 0usize;

        for leg in LegId::ALL {
            let idx = leg.index();
            let now_c = curr_contacts.get(idx).copied().unwrap_or(false);
            let prev_c = self.prev_contacts.get(idx).copied().unwrap_or(false);
            let (Some(curr_f), Some(prev_f)) = (curr_feet.get(idx), self.prev_feet_body.get(idx))
            else {
                continue;
            };

            if now_c {
                sum_z += -curr_f.z;
                contact_count += 1;
                if prev_c {
                    // Stationary stance foot moving backward in body frame implies forward body motion.
                    sum_dx += -(curr_f.x - prev_f.x);
                    sum_dy += -(curr_f.y - prev_f.y);
                    disp_count += 1;
                }
            }
        }

        if contact_count > 0 {
            self.pose.position.z = sum_z / (contact_count as f64);
        }

        let dt_s = prev_ts.elapsed_secs(state.timestamp).as_f64();
        if disp_count > 0 {
            let dx_b = sum_dx / (disp_count as f64);
            let dy_b = sum_dy / (disp_count as f64);
            let yaw = self.pose.orientation.yaw.as_f64();
            let c = libm::cos(yaw);
            let s = libm::sin(yaw);

            self.pose.position.x += dx_b * c - dy_b * s;
            self.pose.position.y += dx_b * s + dy_b * c;

            if dt_s > 1e-6 {
                self.twist.linear_x = MetersPerSecond::new(dx_b / dt_s);
                self.twist.linear_y = MetersPerSecond::new(dy_b / dt_s);
            }
        } else {
            self.twist.linear_x = MetersPerSecond::new(0.0);
            self.twist.linear_y = MetersPerSecond::new(0.0);
        }

        self.prev_feet_body = curr_feet;
        self.prev_contacts = curr_contacts;
        self.last_timestamp = Some(state.timestamp);
        Ok((self.pose, self.twist))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use core::f64::consts::PI;
    use rustrbo_core::locomotion::{
        FootContact, JointId, JointRole, JointState, NUM_QUADRUPED_JOINTS,
    };

    fn make_quad_state(
        ts_ms: u64,
        thigh_fl: f64,
        calf_fl: f64,
        fl_contact: bool,
        thigh_fr: f64,
        calf_fr: f64,
        fr_contact: bool,
    ) -> QuadrupedState {
        let mut joints =
            [JointState::zeroed(JointId::new(LegId::FrontLeft, JointRole::HipAbduction));
                NUM_QUADRUPED_JOINTS];
        for (i, joint) in joints.iter_mut().enumerate() {
            if let Some(id) = JointId::from_motor_index(i as u8) {
                *joint = JointState::zeroed(id);
            }
        }
        // FL thigh & calf
        joints[1].position = Radians::new(thigh_fl);
        joints[2].position = Radians::new(calf_fl);
        // FR thigh & calf
        joints[4].position = Radians::new(thigh_fr);
        joints[5].position = Radians::new(calf_fr);

        QuadrupedState {
            timestamp: TimestampNs::from_millis(ts_ms),
            joints,
            contacts: [
                FootContact {
                    leg: LegId::FrontLeft,
                    in_contact: fl_contact,
                    normal_force_n: if fl_contact { 40.0 } else { 0.0 },
                },
                FootContact {
                    leg: LegId::FrontRight,
                    in_contact: fr_contact,
                    normal_force_n: if fr_contact { 40.0 } else { 0.0 },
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
            ],
        }
    }

    #[test]
    fn wheel_odometry_straight_and_full_circle() {
        let track = 0.40;
        let mut odom = WheelOdometryIntegrator::new(Meters::new(track));

        // Straight line 2.0 m over 2.0 s.
        let s0 = WheelOdometry {
            timestamp: TimestampNs::from_millis(0),
            left_vel: MetersPerSecond::new(1.0),
            right_vel: MetersPerSecond::new(1.0),
            left_dist: Meters::new(0.0),
            right_dist: Meters::new(0.0),
        };
        let s1 = WheelOdometry {
            timestamp: TimestampNs::from_millis(2000),
            left_vel: MetersPerSecond::new(1.0),
            right_vel: MetersPerSecond::new(1.0),
            left_dist: Meters::new(2.0),
            right_dist: Meters::new(2.0),
        };
        odom.update(&s0).expect("s0");
        let (p, tw) = odom.update(&s1).expect("s1");
        assert!((p.x.as_f64() - 2.0).abs() < 1e-9);
        assert!(p.y.as_f64().abs() < 1e-9);
        assert!((tw.linear_x.as_f64() - 1.0).abs() < 1e-9);

        // Full 360-degree circle of radius R = 1.0 m returns to origin.
        odom.reset(Pose2D::default());
        let radius = 1.0;
        let steps = 400usize;
        let mut dl_acc = 0.0;
        let mut dr_acc = 0.0;
        let dtheta = 2.0 * PI / (steps as f64);
        let dl_step = (radius - 0.5 * track) * dtheta;
        let dr_step = (radius + 0.5 * track) * dtheta;

        odom.update(&WheelOdometry {
            timestamp: TimestampNs::from_millis(0),
            ..WheelOdometry::default()
        })
        .expect("init");

        for i in 1..=steps {
            dl_acc += dl_step;
            dr_acc += dr_step;
            odom.update(&WheelOdometry {
                timestamp: TimestampNs::from_millis((i as u64) * 20),
                left_vel: MetersPerSecond::new(0.0),
                right_vel: MetersPerSecond::new(0.0),
                left_dist: Meters::new(dl_acc),
                right_dist: Meters::new(dr_acc),
            })
            .expect("circle");
        }
        let end = odom.pose();
        assert!(end.x.as_f64().abs() < 1e-4, "end.x={}", end.x.as_f64());
        assert!(end.y.as_f64().abs() < 1e-4, "end.y={}", end.y.as_f64());
        assert!(
            end.theta.as_f64().abs() < 1e-4,
            "end.theta={}",
            end.theta.as_f64()
        );
    }

    #[test]
    fn wheel_odometry_rejects_invalid_inputs() {
        let mut bad_track = WheelOdometryIntegrator::new(Meters::new(0.0));
        assert_eq!(
            bad_track.update(&WheelOdometry::default()),
            Err(CoreError::OutOfRange)
        );
        let mut odom = WheelOdometryIntegrator::new(Meters::new(0.3));
        assert_eq!(
            odom.update(&WheelOdometry {
                left_dist: Meters::new(f64::NAN),
                ..WheelOdometry::default()
            }),
            Err(CoreError::InvalidInput)
        );
    }

    #[test]
    fn legged_odometry_uses_stance_leg_and_ignores_swing_leg() {
        let params = LegKinematicsParams::default();
        let mut lo = LeggedOdometryIntegrator::new(params);

        // FL is in contact; FR is swinging wildly and must be ignored.
        let s0 = make_quad_state(0, 0.4, -0.8, true, 0.1, -0.3, false);
        let s1 = make_quad_state(100, 0.6, -0.8, true, 0.9, -1.2, false);

        lo.update(&s0, Some(Radians::new(0.0))).expect("s0");
        let (pose, twist) = lo.update(&s1, Some(Radians::new(0.0))).expect("s1");

        // Increasing thigh q1 moves foot toward -X in body frame (x = -L2*sin(q1) - L3*sin(q1+q2)),
        // so the robot body must move forward (+X).
        assert!(
            pose.position.x > 0.01,
            "expected forward motion, got {}",
            pose.position.x
        );
        assert!(
            pose.position.z > 0.25,
            "expected positive body height, got {}",
            pose.position.z
        );
        assert!(twist.linear_x.as_f64() > 0.1);

        // Compare against identical FL motion while FR stays constant — must match exactly.
        let mut lo_ref = LeggedOdometryIntegrator::new(params);
        let r0 = make_quad_state(0, 0.4, -0.8, true, 0.4, -0.8, false);
        let r1 = make_quad_state(100, 0.6, -0.8, true, 0.4, -0.8, false);
        lo_ref.update(&r0, Some(Radians::new(0.0))).expect("r0");
        let (pose_ref, _) = lo_ref.update(&r1, Some(Radians::new(0.0))).expect("r1");
        assert!((pose.position.x - pose_ref.position.x).abs() < 1e-12);
        assert!((pose.position.y - pose_ref.position.y).abs() < 1e-12);
    }
}
