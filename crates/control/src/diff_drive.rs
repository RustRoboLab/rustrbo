//! Differential-drive kinematics and velocity controller.

use crate::pid::{PidController, PidParams, SlewRateLimiter};
use rustrbo_core::geometry::Twist;
use rustrbo_core::locomotion::{ActuatorOutput, LocomotionCommand, WheelCommand};
use rustrbo_core::traits::{CoreError, LocomotionController};
use rustrbo_core::units::{Meters, MetersPerSecond, MetersPerSecondSq, RadiansPerSecond, Seconds};
use serde::{Deserialize, Serialize};

/// Geometric and dynamic parameters for a differential-drive robot.
#[derive(Copy, Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct DiffDriveParams {
    pub wheel_radius: Meters,
    pub track_width: Meters,
    pub max_wheel_vel: MetersPerSecond,
    pub max_wheel_accel: MetersPerSecondSq,
    pub pid: PidParams,
}

/// Forward and inverse kinematics for differential-drive locomotion.
#[derive(Copy, Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct DiffDriveKinematics {
    pub wheel_radius: Meters,
    pub track_width: Meters,
    pub max_wheel_vel: MetersPerSecond,
}

impl DiffDriveKinematics {
    pub const fn new(
        wheel_radius: Meters,
        track_width: Meters,
        max_wheel_vel: MetersPerSecond,
    ) -> Self {
        Self {
            wheel_radius,
            track_width,
            max_wheel_vel,
        }
    }

    /// Maps a body-frame `Twist` into `(left_vel, right_vel)` wheel linear speeds.
    ///
    /// Proportionally scales both wheels when either exceeds `max_wheel_vel` so
    /// the commanded turning curvature is preserved.
    pub fn inverse(&self, twist: Twist) -> Result<(MetersPerSecond, MetersPerSecond), CoreError> {
        if !twist.is_finite() {
            return Err(CoreError::InvalidInput);
        }
        let max_v = libm::fabs(self.max_wheel_vel.as_f64());
        if !max_v.is_finite() || max_v <= 0.0 {
            return Err(CoreError::OutOfRange);
        }

        let half_track = 0.5 * self.track_width.as_f64();
        let mut left = twist.linear_x.as_f64() - twist.angular_z.as_f64() * half_track;
        let mut right = twist.linear_x.as_f64() + twist.angular_z.as_f64() * half_track;

        let peak = libm::fmax(libm::fabs(left), libm::fabs(right));
        if peak > max_v {
            let scale = max_v / peak;
            left *= scale;
            right *= scale;
        }

        Ok((MetersPerSecond::new(left), MetersPerSecond::new(right)))
    }

    /// Maps wheel linear velocities into body-frame `Twist`.
    pub fn forward(
        &self,
        left: MetersPerSecond,
        right: MetersPerSecond,
    ) -> Result<Twist, CoreError> {
        let track = self.track_width.as_f64();
        if !left.is_finite() || !right.is_finite() || !track.is_finite() || track <= 0.0 {
            return Err(CoreError::InvalidInput);
        }
        let linear_x = 0.5 * (left.as_f64() + right.as_f64());
        let angular_z = (right.as_f64() - left.as_f64()) / track;
        Ok(Twist::new(
            MetersPerSecond::new(linear_x),
            MetersPerSecond::new(0.0),
            RadiansPerSecond::new(angular_z),
        ))
    }

    /// Converts wheel linear speed to wheel angular speed.
    pub fn wheel_angular_vel(
        &self,
        linear: MetersPerSecond,
    ) -> Result<RadiansPerSecond, CoreError> {
        let r = self.wheel_radius.as_f64();
        if !linear.is_finite() || !r.is_finite() || r <= 0.0 {
            return Err(CoreError::InvalidInput);
        }
        Ok(RadiansPerSecond::new(linear.as_f64() / r))
    }
}

/// Differential-drive controller combining kinematics, slew-rate limiting, and optional closed-loop PID.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct DiffDriveController {
    kinematics: DiffDriveKinematics,
    left_limiter: SlewRateLimiter,
    right_limiter: SlewRateLimiter,
    left_pid: PidController,
    right_pid: PidController,
}

impl DiffDriveController {
    pub fn new(params: DiffDriveParams) -> Self {
        let max_accel = params.max_wheel_accel.as_f64();
        Self {
            kinematics: DiffDriveKinematics::new(
                params.wheel_radius,
                params.track_width,
                params.max_wheel_vel,
            ),
            left_limiter: SlewRateLimiter::new(max_accel, 0.0),
            right_limiter: SlewRateLimiter::new(max_accel, 0.0),
            left_pid: PidController::new(params.pid),
            right_pid: PidController::new(params.pid),
        }
    }

    /// Computes slew-rate-limited wheel targets plus closed-loop PID trim using measured wheel speeds.
    pub fn compute_with_feedback(
        &mut self,
        cmd: &LocomotionCommand,
        measured_left: MetersPerSecond,
        measured_right: MetersPerSecond,
        dt: Seconds,
    ) -> Result<WheelCommand, CoreError> {
        if !dt.is_finite() || dt.as_f64() <= 0.0 {
            return Err(CoreError::InvalidInput);
        }
        let (target_l, target_r) = self.kinematics.inverse(cmd.twist)?;
        let ramped_l = self.left_limiter.update(target_l.as_f64(), dt);
        let ramped_r = self.right_limiter.update(target_r.as_f64(), dt);

        let trim_l = self.left_pid.update(ramped_l, measured_left.as_f64(), dt);
        let trim_r = self.right_pid.update(ramped_r, measured_right.as_f64(), dt);

        let max_v = self.kinematics.max_wheel_vel;
        let out_l = MetersPerSecond::new(ramped_l + trim_l).clamp_abs(max_v);
        let out_r = MetersPerSecond::new(ramped_r + trim_r).clamp_abs(max_v);

        Ok(WheelCommand {
            timestamp: cmd.timestamp,
            left_vel: out_l,
            right_vel: out_r,
        })
    }
}

impl LocomotionController for DiffDriveController {
    fn compute(
        &mut self,
        cmd: &LocomotionCommand,
        dt: Seconds,
    ) -> Result<ActuatorOutput, CoreError> {
        if !dt.is_finite() || dt.as_f64() <= 0.0 {
            return Err(CoreError::InvalidInput);
        }
        let (target_l, target_r) = self.kinematics.inverse(cmd.twist)?;
        let left_vel = MetersPerSecond::new(self.left_limiter.update(target_l.as_f64(), dt));
        let right_vel = MetersPerSecond::new(self.right_limiter.update(target_r.as_f64(), dt));
        Ok(ActuatorOutput::Wheels(WheelCommand {
            timestamp: cmd.timestamp,
            left_vel,
            right_vel,
        }))
    }

    fn reset(&mut self) {
        self.left_limiter.reset(0.0);
        self.right_limiter.reset(0.0);
        self.left_pid.reset();
        self.right_pid.reset();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use rustrbo_core::locomotion::GaitType;
    use rustrbo_core::units::TimestampNs;

    fn test_params() -> DiffDriveParams {
        DiffDriveParams {
            wheel_radius: Meters::new(0.05),
            track_width: Meters::new(0.30),
            max_wheel_vel: MetersPerSecond::new(1.5),
            max_wheel_accel: MetersPerSecondSq::new(2.0),
            pid: PidParams::new(1.0, 0.2, 0.01, 1.0, 1.5),
        }
    }

    #[test]
    fn inverse_forward_kinematics_roundtrip() {
        let kin = DiffDriveKinematics::new(
            Meters::new(0.05),
            Meters::new(0.30),
            MetersPerSecond::new(2.0),
        );
        let twist = Twist::new(
            MetersPerSecond::new(0.8),
            MetersPerSecond::new(0.0),
            RadiansPerSecond::new(1.2),
        );
        let (l, r) = kin.inverse(twist).expect("ik");
        let back = kin.forward(l, r).expect("fk");
        assert!((back.linear_x.as_f64() - twist.linear_x.as_f64()).abs() < 1e-9);
        assert!((back.angular_z.as_f64() - twist.angular_z.as_f64()).abs() < 1e-9);
        assert!(
            (kin.wheel_angular_vel(MetersPerSecond::new(0.5))
                .expect("w")
                .as_f64()
                - 10.0)
                .abs()
                < 1e-9
        );
    }

    #[test]
    fn inverse_desaturates_preserving_ratio() {
        let kin = DiffDriveKinematics::new(
            Meters::new(0.05),
            Meters::new(0.30),
            MetersPerSecond::new(1.0),
        );
        let twist = Twist::new(
            MetersPerSecond::new(2.0),
            MetersPerSecond::new(0.0),
            RadiansPerSecond::new(4.0),
        );
        let (l_raw, r_raw) = (2.0 - 0.6, 2.0 + 0.6);
        let (l, r) = kin.inverse(twist).expect("ik");
        assert!(r.as_f64().abs() <= 1.0 + 1e-9);
        assert!(l.as_f64().abs() <= 1.0 + 1e-9);
        assert!((l.as_f64() / r.as_f64() - l_raw / r_raw).abs() < 1e-9);
    }

    #[test]
    fn controller_respects_slew_rate_and_reset() {
        let mut ctrl = DiffDriveController::new(test_params());
        let cmd = LocomotionCommand {
            timestamp: TimestampNs::from_millis(100),
            twist: Twist::new(
                MetersPerSecond::new(1.2),
                MetersPerSecond::new(0.0),
                RadiansPerSecond::new(0.0),
            ),
            body_height: None,
            body_pitch: None,
            step_height: None,
            gait: GaitType::Stand,
        };
        let dt = Seconds::new(0.1);
        let out = ctrl.compute(&cmd, dt).expect("compute");
        match out {
            ActuatorOutput::Wheels(w) => {
                assert!((w.left_vel.as_f64() - 0.2).abs() < 1e-9);
                assert!((w.right_vel.as_f64() - 0.2).abs() < 1e-9);
            }
            ActuatorOutput::Quadruped(_) => panic!("expected wheel output"),
        }
        ctrl.reset();
        let closed = ctrl
            .compute_with_feedback(
                &cmd,
                MetersPerSecond::new(0.0),
                MetersPerSecond::new(0.0),
                dt,
            )
            .expect("closed");
        assert!(closed.left_vel.as_f64() > 0.2);
    }
}
