//! Zero-allocation 5-state Extended Kalman Filter fusing odometry twist and IMU.
//!
//! State vector: `x = [px, py, theta, v, omega]`.

use rustrbo_core::geometry::{OrientationRpy, Pose2D, Pose3D, Twist, Vec3, normalize_angle};
use rustrbo_core::sensors::ImuSample;
use rustrbo_core::traits::StateEstimator;
use rustrbo_core::units::{Meters, MetersPerSecond, Radians, RadiansPerSecond, Seconds};
use serde::{Deserialize, Serialize};

pub const STATE_DIM: usize = 5;

/// Process and measurement noise variances for `PlanarEkf`.
#[derive(Copy, Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct EkfConfig {
    pub q_pos: f64,
    pub q_theta: f64,
    pub q_vel: f64,
    pub q_omega: f64,
    pub r_odom_v: f64,
    pub r_odom_omega: f64,
    pub r_imu_yaw: f64,
    pub r_imu_omega: f64,
    pub initial_cov: f64,
}

impl Default for EkfConfig {
    fn default() -> Self {
        Self {
            q_pos: 1e-3,
            q_theta: 1e-3,
            q_vel: 5e-2,
            q_omega: 5e-2,
            r_odom_v: 2e-2,
            r_odom_omega: 5e-1,
            r_imu_yaw: 5e-3,
            r_imu_omega: 1e-2,
            initial_cov: 1e-2,
        }
    }
}

/// Stack-allocated 5-state planar Extended Kalman Filter (`[px, py, theta, v, omega]`).
///
/// Uses sequential scalar Kalman updates for measurement assimilation, avoiding
/// matrix inversion and guaranteeing zero heap allocations per tick.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct PlanarEkf {
    config: EkfConfig,
    x: [f64; STATE_DIM],
    p: [[f64; STATE_DIM]; STATE_DIM],
    roll: Radians,
    pitch: Radians,
    z: Meters,
}

impl PlanarEkf {
    pub fn new(config: EkfConfig) -> Self {
        let mut ekf = Self {
            config,
            x: [0.0; STATE_DIM],
            p: [[0.0; STATE_DIM]; STATE_DIM],
            roll: Radians::new(0.0),
            pitch: Radians::new(0.0),
            z: Meters::new(0.0),
        };
        ekf.reset_covariance();
        ekf
    }

    pub fn reset(&mut self, initial_pose: Pose3D) {
        self.x = [
            initial_pose.position.x,
            initial_pose.position.y,
            normalize_angle(initial_pose.orientation.yaw).as_f64(),
            0.0,
            0.0,
        ];
        self.roll = initial_pose.orientation.roll;
        self.pitch = initial_pose.orientation.pitch;
        self.z = Meters::new(initial_pose.position.z);
        self.reset_covariance();
    }

    fn reset_covariance(&mut self) {
        let c = self.config.initial_cov.max(1e-6);
        self.p = [[0.0; STATE_DIM]; STATE_DIM];
        for i in 0..STATE_DIM {
            if let Some(row) = self.p.get_mut(i)
                && let Some(cell) = row.get_mut(i)
            {
                *cell = c;
            }
        }
    }

    /// Updates the cached vertical height (e.g., from legged contact odometry).
    pub fn set_height(&mut self, z: Meters) {
        if z.is_finite() {
            self.z = z;
        }
    }

    #[inline]
    pub fn pose2d(&self) -> Pose2D {
        Pose2D::new(
            Meters::new(self.x[0]),
            Meters::new(self.x[1]),
            Radians::new(self.x[2]),
        )
    }

    #[inline]
    pub fn twist(&self) -> Twist {
        Twist::new(
            MetersPerSecond::new(self.x[3]),
            MetersPerSecond::new(0.0),
            RadiansPerSecond::new(self.x[4]),
        )
    }

    #[inline]
    pub const fn covariance(&self) -> &[[f64; STATE_DIM]; STATE_DIM] {
        &self.p
    }

    /// Runs the nonlinear unicycle motion prediction step over `dt`.
    pub fn predict(&mut self, dt: Seconds) {
        let dt_s = dt.as_f64();
        if !dt_s.is_finite() || dt_s <= 0.0 {
            return;
        }

        let px = self.x[0];
        let py = self.x[1];
        let theta = self.x[2];
        let v = self.x[3];
        let omega = self.x[4];

        let sin_t = libm::sin(theta);
        let cos_t = libm::cos(theta);

        self.x[0] = px + v * cos_t * dt_s;
        self.x[1] = py + v * sin_t * dt_s;
        self.x[2] = normalize_angle(Radians::new(theta + omega * dt_s)).as_f64();

        // Linearized Jacobian F = df/dx.
        let mut f = [[0.0_f64; STATE_DIM]; STATE_DIM];
        for (i, row) in f.iter_mut().enumerate() {
            if let Some(diag) = row.get_mut(i) {
                *diag = 1.0;
            }
        }
        f[0][2] = -v * sin_t * dt_s;
        f[0][3] = cos_t * dt_s;
        f[1][2] = v * cos_t * dt_s;
        f[1][3] = sin_t * dt_s;
        f[2][4] = dt_s;

        // FP = F * P
        let mut fp = [[0.0_f64; STATE_DIM]; STATE_DIM];
        for i in 0..STATE_DIM {
            for j in 0..STATE_DIM {
                let mut sum = 0.0;
                for k in 0..STATE_DIM {
                    sum += f[i][k] * self.p[k][j];
                }
                fp[i][j] = sum;
            }
        }

        // P = FP * F^T + Q * dt
        let q = [
            self.config.q_pos,
            self.config.q_pos,
            self.config.q_theta,
            self.config.q_vel,
            self.config.q_omega,
        ];
        let mut p_next = [[0.0_f64; STATE_DIM]; STATE_DIM];
        for i in 0..STATE_DIM {
            for j in 0..STATE_DIM {
                let mut sum = 0.0;
                for k in 0..STATE_DIM {
                    sum += fp[i][k] * f[j][k];
                }
                if i == j {
                    sum += q[i] * dt_s;
                }
                p_next[i][j] = sum;
            }
        }

        // Enforce exact symmetry.
        for i in 0..STATE_DIM {
            for j in (i + 1)..STATE_DIM {
                let avg = 0.5 * (p_next[i][j] + p_next[j][i]);
                p_next[i][j] = avg;
                p_next[j][i] = avg;
            }
        }
        self.p = p_next;
    }

    /// Predicts forward by `dt` and assimilates linear/angular velocity from odometry.
    pub fn update_odometry_twist(&mut self, twist: Twist, dt: Seconds) {
        self.predict(dt);
        if twist.linear_x.is_finite() {
            self.update_scalar(3, twist.linear_x.as_f64(), self.config.r_odom_v, false);
        }
        if twist.angular_z.is_finite() {
            self.update_scalar(4, twist.angular_z.as_f64(), self.config.r_odom_omega, false);
        }
    }

    /// Performs a scalar Kalman measurement update directly observing state index `idx`.
    fn update_scalar(&mut self, idx: usize, measurement: f64, variance: f64, is_angle: bool) {
        if !measurement.is_finite() || !variance.is_finite() || variance <= 0.0 {
            return;
        }
        let (Some(&x_i), Some(&p_ii)) = (self.x.get(idx), self.p.get(idx).and_then(|r| r.get(idx)))
        else {
            return;
        };

        let denom = p_ii + variance;
        if denom <= 1e-12 || !denom.is_finite() {
            return;
        }

        let innovation = if is_angle {
            normalize_angle(Radians::new(measurement - x_i)).as_f64()
        } else {
            measurement - x_i
        };

        // Kalman gain column K = P[:, idx] / (P[idx][idx] + R).
        let mut k = [0.0_f64; STATE_DIM];
        let mut p_row = [0.0_f64; STATE_DIM];
        for i in 0..STATE_DIM {
            k[i] = self.p[i][idx] / denom;
            p_row[i] = self.p[idx][i];
        }

        for i in 0..STATE_DIM {
            self.x[i] += k[i] * innovation;
        }
        self.x[2] = normalize_angle(Radians::new(self.x[2])).as_f64();

        for i in 0..STATE_DIM {
            for j in 0..STATE_DIM {
                self.p[i][j] -= k[i] * p_row[j];
            }
        }

        // Enforce symmetry and guard diagonal positivity.
        for i in 0..STATE_DIM {
            if self.p[i][i] < 1e-9 {
                self.p[i][i] = 1e-9;
            }
            for j in (i + 1)..STATE_DIM {
                let avg = 0.5 * (self.p[i][j] + self.p[j][i]);
                self.p[i][j] = avg;
                self.p[j][i] = avg;
            }
        }
    }
}

impl StateEstimator for PlanarEkf {
    fn update_imu(&mut self, imu: &ImuSample) {
        if imu.orientation.roll.is_finite() {
            self.roll = imu.orientation.roll;
        }
        if imu.orientation.pitch.is_finite() {
            self.pitch = imu.orientation.pitch;
        }
        if imu.orientation.yaw.is_finite() {
            self.update_scalar(2, imu.orientation.yaw.as_f64(), self.config.r_imu_yaw, true);
        }
        if imu.gyro.z.is_finite() {
            self.update_scalar(4, imu.gyro.z, self.config.r_imu_omega, false);
        }
    }

    fn pose(&self) -> Pose3D {
        Pose3D::new(
            Vec3::new(self.x[0], self.x[1], self.z.as_f64()),
            OrientationRpy::new(self.roll, self.pitch, Radians::new(self.x[2])),
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use core::f64::consts::PI;
    use rustrbo_core::units::TimestampNs;

    #[test]
    fn ekf_reduces_drift_on_noisy_circular_trajectory() {
        let mut ekf = PlanarEkf::new(EkfConfig::default());
        let dt = Seconds::new(0.02);
        let dt_s = dt.as_f64();
        let v_true = 0.8_f64;
        let omega_true = 0.5_f64; // full circle in ~12.57 s
        let steps = ((2.0 * PI / omega_true) / dt_s) as usize;

        let mut true_x = 0.0_f64;
        let mut true_y = 0.0_f64;
        let mut true_theta = 0.0_f64;

        let mut odom_x = 0.0_f64;
        let mut odom_y = 0.0_f64;
        let mut odom_theta = 0.0_f64;

        for i in 0..steps {
            let phase = i as f64;
            // Deterministic pseudo-noise + significant wheel odometry yaw bias.
            let odom_v = v_true + 0.03 * libm::sin(0.37 * phase);
            let odom_w = omega_true + 0.14 + 0.04 * libm::cos(0.53 * phase);

            let imu_yaw =
                normalize_angle(Radians::new(true_theta + 0.008 * libm::sin(0.71 * phase)));
            let imu_w = omega_true + 0.01 * libm::cos(0.41 * phase);

            // Ground truth update.
            true_x += v_true * libm::cos(true_theta) * dt_s;
            true_y += v_true * libm::sin(true_theta) * dt_s;
            true_theta = normalize_angle(Radians::new(true_theta + omega_true * dt_s)).as_f64();

            // Raw wheel odometry dead-reckoning.
            odom_x += odom_v * libm::cos(odom_theta) * dt_s;
            odom_y += odom_v * libm::sin(odom_theta) * dt_s;
            odom_theta = normalize_angle(Radians::new(odom_theta + odom_w * dt_s)).as_f64();

            // EKF update fusing biased odom twist with IMU yaw & gyro.
            ekf.update_odometry_twist(
                Twist::new(
                    MetersPerSecond::new(odom_v),
                    MetersPerSecond::new(0.0),
                    RadiansPerSecond::new(odom_w),
                ),
                dt,
            );
            ekf.update_imu(&ImuSample {
                timestamp: TimestampNs::from_millis((i as u64) * 20),
                accel: Vec3::new(0.0, 0.0, 9.81),
                gyro: Vec3::new(0.0, 0.0, imu_w),
                orientation: OrientationRpy::new(Radians::new(0.0), Radians::new(0.0), imu_yaw),
            });
        }

        let ekf_pose = ekf.pose2d();
        let odom_pos_err = libm::hypot(odom_x - true_x, odom_y - true_y);
        let ekf_pos_err = libm::hypot(ekf_pose.x.as_f64() - true_x, ekf_pose.y.as_f64() - true_y);

        let odom_yaw_err = normalize_angle(Radians::new(odom_theta - true_theta))
            .as_f64()
            .abs();
        let ekf_yaw_err = normalize_angle(Radians::new(ekf_pose.theta.as_f64() - true_theta))
            .as_f64()
            .abs();

        assert!(
            ekf_pos_err < odom_pos_err * 0.25,
            "EKF pos err {ekf_pos_err:.4} should beat raw odom {odom_pos_err:.4}"
        );
        assert!(
            ekf_yaw_err < odom_yaw_err * 0.25,
            "EKF yaw err {ekf_yaw_err:.4} should beat raw odom {odom_yaw_err:.4}"
        );
    }

    #[test]
    fn ekf_handles_yaw_wraparound_without_jumping() {
        let mut ekf = PlanarEkf::new(EkfConfig::default());
        ekf.reset(Pose3D::new(
            Vec3::new(0.0, 0.0, 0.0),
            OrientationRpy::new(
                Radians::new(0.0),
                Radians::new(0.0),
                Radians::new(PI - 0.05),
            ),
        ));
        ekf.update_imu(&ImuSample {
            timestamp: TimestampNs::from_millis(20),
            accel: Vec3::default(),
            gyro: Vec3::new(0.0, 0.0, 0.0),
            orientation: OrientationRpy::new(
                Radians::new(0.0),
                Radians::new(0.0),
                Radians::new(-PI + 0.05),
            ),
        });
        let yaw = ekf.pose2d().theta.as_f64();
        assert!(
            yaw.abs() > PI - 0.15,
            "yaw jumped across +/-pi boundary: {yaw}"
        );
    }

    #[test]
    fn covariance_stays_finite_and_positive_diagonal() {
        let mut ekf = PlanarEkf::new(EkfConfig::default());
        let dt = Seconds::new(0.05);
        for _ in 0..100 {
            ekf.update_odometry_twist(
                Twist::new(
                    MetersPerSecond::new(0.5),
                    MetersPerSecond::new(0.0),
                    RadiansPerSecond::new(0.2),
                ),
                dt,
            );
            ekf.update_imu(&ImuSample {
                timestamp: TimestampNs::from_millis(50),
                accel: Vec3::new(0.0, 0.0, 9.81),
                gyro: Vec3::new(0.0, 0.0, 0.2),
                orientation: OrientationRpy::new(
                    Radians::new(0.0),
                    Radians::new(0.0),
                    Radians::new(0.1),
                ),
            });
        }
        let p = ekf.covariance();
        for i in 0..STATE_DIM {
            assert!(
                p[i][i].is_finite() && p[i][i] > 0.0,
                "bad diag p[{i}][{i}]={}",
                p[i][i]
            );
            for j in 0..STATE_DIM {
                assert!(p[i][j].is_finite());
                assert!((p[i][j] - p[j][i]).abs() < 1e-12);
            }
        }
    }
}
