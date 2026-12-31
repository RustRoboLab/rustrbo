//! Quadruped 3-DOF analytical Inverse Kinematics, trot/crawl gait generator,
//! stair-climbing adaptation (step height & body pitch), and MIT/FOC command output.

use core::f64::consts::PI;

use rustrbo_core::geometry::Vec3;
use rustrbo_core::locomotion::{
    ActuatorOutput, GaitType, JointCommand, JointId, JointRole, LegId, LocomotionCommand, NUM_LEGS,
    QuadrupedCommand,
};
use rustrbo_core::traits::{CoreError, LocomotionController};
use rustrbo_core::units::{Meters, NewtonMeters, Radians, RadiansPerSecond, Seconds};
use serde::{Deserialize, Serialize};

/// Geometric and actuator limits for a 12-DOF quadruped robot.
#[derive(Copy, Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct QuadrupedGeometry {
    pub hip_length: Meters,
    pub thigh_length: Meters,
    pub calf_length: Meters,
    pub body_length: Meters,
    pub body_width: Meters,
    pub nominal_body_height: Meters,
    pub min_body_height: Meters,
    pub max_body_height: Meters,
    pub max_step_height: Meters,
    pub max_joint_torque: NewtonMeters,
    pub max_joint_vel: RadiansPerSecond,
    pub default_kp: f32,
    pub default_kd: f32,
    pub mass_kg: f64,
}

impl Default for QuadrupedGeometry {
    fn default() -> Self {
        Self {
            hip_length: Meters::new(0.08),
            thigh_length: Meters::new(0.21),
            calf_length: Meters::new(0.21),
            body_length: Meters::new(0.42),
            body_width: Meters::new(0.22),
            nominal_body_height: Meters::new(0.28),
            min_body_height: Meters::new(0.16),
            max_body_height: Meters::new(0.36),
            max_step_height: Meters::new(0.19),
            max_joint_torque: NewtonMeters::new(24.0),
            max_joint_vel: RadiansPerSecond::new(18.0),
            default_kp: 35.0,
            default_kd: 1.2,
            mass_kg: 14.0,
        }
    }
}

/// Gait timing and stair-climbing parameters.
#[derive(Copy, Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct TrotGaitParams {
    pub cycle_period: Seconds,
    pub stance_fraction: f64,
    pub nominal_step_height: Meters,
    pub stair_step_height: Meters,
    pub stair_body_pitch: Radians,
}

impl Default for TrotGaitParams {
    fn default() -> Self {
        Self {
            cycle_period: Seconds::new(0.50),
            stance_fraction: 0.55,
            nominal_step_height: Meters::new(0.06),
            stair_step_height: Meters::new(0.17),
            stair_body_pitch: Radians::new(0.22),
        }
    }
}

/// Analytical joint angles for a single 3-DOF quadruped leg.
#[derive(Copy, Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct LegAngles {
    pub hip: Radians,
    pub thigh: Radians,
    pub calf: Radians,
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

#[inline]
const fn leg_phase_offset(leg: LegId, gait: GaitType) -> f64 {
    match gait {
        GaitType::Stand => 0.0,
        GaitType::Trot | GaitType::StairClimb => match leg {
            LegId::FrontLeft | LegId::RearRight => 0.0,
            LegId::FrontRight | LegId::RearLeft => 0.5,
        },
        GaitType::Crawl => match leg {
            LegId::FrontLeft => 0.0,
            LegId::RearRight => 0.25,
            LegId::FrontRight => 0.5,
            LegId::RearLeft => 0.75,
        },
    }
}

/// Computes exact 3-DOF analytical inverse kinematics for one leg in its hip frame.
///
/// Hip frame convention: `+X` forward, `+Y` left, `+Z` up (foot sits at `z < 0`).
pub fn solve_leg_ik(
    geom: &QuadrupedGeometry,
    leg: LegId,
    foot: Vec3,
) -> Result<LegAngles, CoreError> {
    if !foot.x.is_finite() || !foot.y.is_finite() || !foot.z.is_finite() {
        return Err(CoreError::InvalidInput);
    }

    let l1 = leg_side_sign(leg) * geom.hip_length.as_f64();
    let l2 = geom.thigh_length.as_f64();
    let l3 = geom.calf_length.as_f64();
    if l2 <= 0.0 || l3 <= 0.0 {
        return Err(CoreError::OutOfRange);
    }

    let d_yz_sq = foot.y * foot.y + foot.z * foot.z;
    let l1_sq = l1 * l1;
    let h_sq = d_yz_sq - l1_sq;
    if h_sq <= 1e-12 {
        return Err(CoreError::OutOfRange);
    }
    let h = libm::sqrt(h_sq);

    // Exact hip abduction angle matching `solve_leg_fk`.
    let denom = l1_sq + h_sq;
    let cos_hip = (l1 * foot.y - h * foot.z) / denom;
    let sin_hip = (h * foot.y + l1 * foot.z) / denom;
    let hip = libm::atan2(sin_hip, cos_hip);

    // Planar 2-link IK in rotated sagittal plane (x, h).
    let r_sq = foot.x * foot.x + h_sq;
    let cos_calf_raw = (r_sq - l2 * l2 - l3 * l3) / (2.0 * l2 * l3);
    if cos_calf_raw < -1.000_001 || cos_calf_raw > 1.000_001 {
        return Err(CoreError::OutOfRange);
    }
    let cos_calf = cos_calf_raw.clamp(-1.0, 1.0);
    // Negative calf angle gives dog-style backward-bending knee configuration.
    let calf = -libm::acos(cos_calf);

    let alpha = libm::atan2(-foot.x, h);
    let beta = libm::atan2(l3 * libm::sin(calf), l2 + l3 * libm::cos(calf));
    let thigh = alpha - beta;

    Ok(LegAngles {
        hip: Radians::new(hip),
        thigh: Radians::new(thigh),
        calf: Radians::new(calf),
    })
}

/// Computes exact 3-DOF forward kinematics for one leg in its hip frame.
pub fn solve_leg_fk(geom: &QuadrupedGeometry, leg: LegId, angles: LegAngles) -> Vec3 {
    let l1 = leg_side_sign(leg) * geom.hip_length.as_f64();
    let l2 = geom.thigh_length.as_f64();
    let l3 = geom.calf_length.as_f64();

    let q0 = angles.hip.as_f64();
    let q1 = angles.thigh.as_f64();
    let q2 = angles.calf.as_f64();

    let x = -l2 * libm::sin(q1) - l3 * libm::sin(q1 + q2);
    let h = l2 * libm::cos(q1) + l3 * libm::cos(q1 + q2);

    let y = l1 * libm::cos(q0) + h * libm::sin(q0);
    let z = l1 * libm::sin(q0) - h * libm::cos(q0);
    Vec3::new(x, y, z)
}

/// 12-DOF quadruped locomotion controller emitting MIT/FOC `JointCommand` frames.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct QuadrupedController {
    geom: QuadrupedGeometry,
    gait_params: TrotGaitParams,
    phase: f64,
    last_foot_targets: [Vec3; NUM_LEGS],
    last_contacts: [bool; NUM_LEGS],
}

impl QuadrupedController {
    pub fn new(geom: QuadrupedGeometry, gait_params: TrotGaitParams) -> Self {
        let h = -geom.nominal_body_height.as_f64();
        let l1 = geom.hip_length.as_f64();
        let initial_feet = [
            Vec3::new(0.0, l1, h),
            Vec3::new(0.0, -l1, h),
            Vec3::new(0.0, l1, h),
            Vec3::new(0.0, -l1, h),
        ];
        Self {
            geom,
            gait_params,
            phase: 0.0,
            last_foot_targets: initial_feet,
            last_contacts: [true; NUM_LEGS],
        }
    }

    #[inline]
    pub const fn foot_targets(&self) -> &[Vec3; NUM_LEGS] {
        &self.last_foot_targets
    }

    #[inline]
    pub const fn contact_plan(&self) -> &[bool; NUM_LEGS] {
        &self.last_contacts
    }

    #[inline]
    pub const fn phase(&self) -> f64 {
        self.phase
    }
}

impl LocomotionController for QuadrupedController {
    fn compute(
        &mut self,
        cmd: &LocomotionCommand,
        dt: Seconds,
    ) -> Result<ActuatorOutput, CoreError> {
        let dt_s = dt.as_f64();
        let period = self.gait_params.cycle_period.as_f64();
        if !dt_s.is_finite()
            || dt_s <= 0.0
            || !period.is_finite()
            || period <= 0.0
            || !cmd.twist.is_finite()
        {
            return Err(CoreError::InvalidInput);
        }

        if cmd.gait != GaitType::Stand {
            self.phase = libm::fmod(self.phase + dt_s / period, 1.0);
        }

        let body_height = cmd
            .body_height
            .unwrap_or(self.geom.nominal_body_height)
            .as_f64()
            .clamp(
                self.geom.min_body_height.as_f64(),
                self.geom.max_body_height.as_f64(),
            );

        let body_pitch = match (cmd.body_pitch, cmd.gait) {
            (Some(p), _) => p.as_f64(),
            (None, GaitType::StairClimb) => self.gait_params.stair_body_pitch.as_f64(),
            (None, _) => 0.0,
        };

        let step_height = match (cmd.step_height, cmd.gait) {
            (Some(h), _) => h.as_f64(),
            (None, GaitType::StairClimb) => self.gait_params.stair_step_height.as_f64(),
            (None, GaitType::Stand) => 0.0,
            (None, _) => self.gait_params.nominal_step_height.as_f64(),
        }
        .clamp(0.0, self.geom.max_step_height.as_f64());

        let stance_fraction = match cmd.gait {
            GaitType::Stand => 1.0,
            GaitType::Crawl => 0.75,
            GaitType::Trot | GaitType::StairClimb => {
                self.gait_params.stance_fraction.clamp(0.25, 0.90)
            }
        };

        let half_body_len = 0.5 * self.geom.body_length.as_f64();
        let half_body_wid = 0.5 * self.geom.body_width.as_f64();
        let vx = cmd.twist.linear_x.as_f64();
        let vy = cmd.twist.linear_y.as_f64();
        let wz = cmd.twist.angular_z.as_f64();

        // Rough stance torque gravity feed-forward shared across feet in contact.
        let stance_count_est = match cmd.gait {
            GaitType::Stand => 4.0,
            GaitType::Crawl => 3.0,
            GaitType::Trot | GaitType::StairClimb => 2.0,
        };
        let leg_gravity_torque =
            (self.geom.mass_kg * 9.81 / stance_count_est) * (0.5 * self.geom.calf_length.as_f64());
        let max_tau = libm::fabs(self.geom.max_joint_torque.as_f64());

        let mut quad_cmd = QuadrupedCommand::zero_torque(cmd.timestamp);

        for leg in LegId::ALL {
            let leg_idx = leg.index();
            let side = leg_side_sign(leg);
            let lon = leg_longitudinal_sign(leg);

            let hip_x = lon * half_body_len;
            let hip_y = side * half_body_wid;

            // Foot linear velocity induced by body yaw rotation about center.
            let vx_leg = vx - wz * hip_y;
            let vy_leg = vy + wz * hip_x;

            let leg_phase = libm::fmod(self.phase + leg_phase_offset(leg, cmd.gait), 1.0);
            let in_stance = leg_phase < stance_fraction;

            let stance_duration = period * stance_fraction;
            let stride_x = vx_leg * stance_duration;
            let stride_y = vy_leg * stance_duration;

            let (dx, dy, dz) = if cmd.gait == GaitType::Stand {
                (0.0, 0.0, 0.0)
            } else if in_stance {
                let s = leg_phase / stance_fraction; // 0..1
                let offset = 0.5 - s; // +0.5 -> -0.5
                (stride_x * offset, stride_y * offset, 0.0)
            } else {
                let swing_frac = (1.0 - stance_fraction).max(1e-6);
                let s = (leg_phase - stance_fraction) / swing_frac; // 0..1
                let offset = -0.5 + s; // -0.5 -> +0.5
                // Smooth half-sine clearance arch.
                let z_lift = step_height * libm::sin(PI * s);
                (stride_x * offset, stride_y * offset, z_lift)
            };

            // Adapt vertical foot height to desired body pitch (positive pitch raises front body).
            let pitch_z_offset = lon * half_body_len * libm::sin(body_pitch);
            let foot = Vec3::new(
                dx,
                side * self.geom.hip_length.as_f64() + dy,
                -body_height + dz + pitch_z_offset,
            );

            let angles = solve_leg_ik(&self.geom, leg, foot)?;

            if let Some(ft) = self.last_foot_targets.get_mut(leg_idx) {
                *ft = foot;
            }
            if let Some(c) = self.last_contacts.get_mut(leg_idx) {
                *c = in_stance;
            }

            let ff_tau = if in_stance {
                NewtonMeters::new(leg_gravity_torque.clamp(-max_tau, max_tau))
            } else {
                NewtonMeters::new(0.0)
            };

            let base_idx = leg_idx * 3;
            let pairs = [
                (JointRole::HipAbduction, angles.hip, NewtonMeters::new(0.0)),
                (
                    JointRole::Thigh,
                    angles.thigh,
                    NewtonMeters::new(ff_tau.as_f64() * 0.5),
                ),
                (JointRole::Calf, angles.calf, ff_tau),
            ];
            for (offset_idx, (role, angle, tau)) in pairs.into_iter().enumerate() {
                if let Some(slot) = quad_cmd.joints.get_mut(base_idx + offset_idx) {
                    *slot = JointCommand {
                        id: JointId::new(leg, role),
                        target_position: angle,
                        target_velocity: RadiansPerSecond::new(0.0),
                        feedforward_torque: tau,
                        kp: self.geom.default_kp,
                        kd: self.geom.default_kd,
                    };
                }
            }
        }

        Ok(ActuatorOutput::Quadruped(quad_cmd))
    }

    fn reset(&mut self) {
        self.phase = 0.0;
        let h = -self.geom.nominal_body_height.as_f64();
        let l1 = self.geom.hip_length.as_f64();
        self.last_foot_targets = [
            Vec3::new(0.0, l1, h),
            Vec3::new(0.0, -l1, h),
            Vec3::new(0.0, l1, h),
            Vec3::new(0.0, -l1, h),
        ];
        self.last_contacts = [true; NUM_LEGS];
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use rustrbo_core::geometry::Twist;
    use rustrbo_core::locomotion::NUM_QUADRUPED_JOINTS;
    use rustrbo_core::units::{MetersPerSecond, TimestampNs};

    #[test]
    fn ik_fk_roundtrip_all_legs() {
        let geom = QuadrupedGeometry::default();
        let test_offsets = [
            (0.0, 0.0, -0.28),
            (0.08, 0.04, -0.26),
            (-0.07, -0.05, -0.30),
            (0.10, 0.02, -0.22),
        ];

        for leg in LegId::ALL {
            let side = leg_side_sign(leg);
            for (x, dy, z) in test_offsets {
                let target = Vec3::new(x, side * geom.hip_length.as_f64() + dy, z);
                let angles = solve_leg_ik(&geom, leg, target).expect("reachable");
                let recovered = solve_leg_fk(&geom, leg, angles);
                assert!(
                    (recovered.x - target.x).abs() < 1e-9
                        && (recovered.y - target.y).abs() < 1e-9
                        && (recovered.z - target.z).abs() < 1e-9,
                    "leg={leg:?} target={target:?} recovered={recovered:?}"
                );
            }
        }
    }

    #[test]
    fn ik_rejects_unreachable_target() {
        let geom = QuadrupedGeometry::default();
        let too_far = Vec3::new(0.0, geom.hip_length.as_f64(), -0.90);
        assert_eq!(
            solve_leg_ik(&geom, LegId::FrontLeft, too_far),
            Err(CoreError::OutOfRange)
        );
        let nan_target = Vec3::new(f64::NAN, 0.08, -0.28);
        assert_eq!(
            solve_leg_ik(&geom, LegId::FrontLeft, nan_target),
            Err(CoreError::InvalidInput)
        );
    }

    #[test]
    fn trot_gait_alternates_diagonal_pairs_and_lifts_swing_feet() {
        let geom = QuadrupedGeometry::default();
        let mut ctrl = QuadrupedController::new(geom, TrotGaitParams::default());
        let cmd = LocomotionCommand {
            timestamp: TimestampNs::from_millis(10),
            twist: Twist::new(
                MetersPerSecond::new(0.4),
                MetersPerSecond::new(0.0),
                RadiansPerSecond::new(0.0),
            ),
            body_height: None,
            body_pitch: None,
            step_height: None,
            gait: GaitType::Trot,
        };

        let mut saw_diagonal_swing = false;
        let mut max_z = -1.0_f64;
        for _ in 0..50 {
            let out = ctrl.compute(&cmd, Seconds::new(0.01)).expect("trot tick");
            assert!(matches!(out, ActuatorOutput::Quadruped(_)));
            let c = ctrl.contact_plan();
            if c[0] && c[3] && !c[1] && !c[2] {
                saw_diagonal_swing = true;
                max_z = max_z.max(ctrl.foot_targets()[1].z);
            }
        }
        assert!(saw_diagonal_swing);
        assert!(
            max_z > -geom.nominal_body_height.as_f64() + 0.03,
            "expected swing foot clearance, got max_z={max_z}"
        );
    }

    #[test]
    fn stair_climb_increases_step_clearance_and_body_pitch() {
        let geom = QuadrupedGeometry::default();
        let mut ctrl = QuadrupedController::new(geom, TrotGaitParams::default());
        let stair_cmd = LocomotionCommand {
            timestamp: TimestampNs::from_millis(10),
            twist: Twist::new(
                MetersPerSecond::new(0.25),
                MetersPerSecond::new(0.0),
                RadiansPerSecond::new(0.0),
            ),
            body_height: None,
            body_pitch: None,
            step_height: Some(Meters::new(0.16)),
            gait: GaitType::StairClimb,
        };

        let mut max_front_z = -1.0_f64;
        let mut front_stance_z = 0.0_f64;
        let mut rear_stance_z = 0.0_f64;
        for step in 0..50 {
            let out = ctrl
                .compute(&stair_cmd, Seconds::new(0.01))
                .expect("stair tick");
            let ActuatorOutput::Quadruped(q) = out else {
                panic!("expected quadruped command");
            };
            assert_eq!(q.joints.len(), NUM_QUADRUPED_JOINTS);
            if step == 0 {
                front_stance_z = ctrl.foot_targets()[0].z;
                rear_stance_z = ctrl.foot_targets()[2].z;
            }
            max_front_z = max_front_z.max(ctrl.foot_targets()[0].z);
        }
        // Positive body pitch lifts front relative to rear.
        assert!(front_stance_z > rear_stance_z);
        assert!(max_front_z - front_stance_z > 0.12);
    }
}
