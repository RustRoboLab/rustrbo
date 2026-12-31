//! Geometry primitives and `no_std` angle normalization utilities.

use crate::units::{Meters, MetersPerSecond, Radians, RadiansPerSecond};
use core::f64::consts::PI;
use serde::{Deserialize, Serialize};

const TWO_PI: f64 = 2.0 * PI;

/// Normalizes an angle to the canonical interval `[-π, π]`.
pub fn normalize_angle(angle: Radians) -> Radians {
    let mut a = libm::fmod(angle.0 + PI, TWO_PI);
    if a < 0.0 {
        a += TWO_PI;
    }
    Radians(a - PI)
}

/// 2D vector in meters or dimensionless coordinates.
#[derive(Copy, Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Vec2 {
    pub x: f64,
    pub y: f64,
}

impl Vec2 {
    #[inline]
    pub const fn new(x: f64, y: f64) -> Self {
        Self { x, y }
    }

    #[inline]
    pub fn norm(self) -> f64 {
        libm::hypot(self.x, self.y)
    }

    #[inline]
    pub fn distance_to(self, other: Self) -> f64 {
        libm::hypot(self.x - other.x, self.y - other.y)
    }
}

/// 3D vector (position, acceleration, angular velocity, etc.).
#[derive(Copy, Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Vec3 {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

impl Vec3 {
    #[inline]
    pub const fn new(x: f64, y: f64, z: f64) -> Self {
        Self { x, y, z }
    }

    #[inline]
    pub fn norm(self) -> f64 {
        libm::sqrt(self.x * self.x + self.y * self.y + self.z * self.z)
    }
}

/// Euler orientation using Roll-Pitch-Yaw (XYZ intrinsic / ZYX extrinsic convention).
#[derive(Copy, Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct OrientationRpy {
    pub roll: Radians,
    pub pitch: Radians,
    pub yaw: Radians,
}

impl OrientationRpy {
    #[inline]
    pub const fn new(roll: Radians, pitch: Radians, yaw: Radians) -> Self {
        Self { roll, pitch, yaw }
    }
}

/// Planar robot pose in world/odom frame.
#[derive(Copy, Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Pose2D {
    pub x: Meters,
    pub y: Meters,
    pub theta: Radians,
}

impl Pose2D {
    #[inline]
    pub const fn new(x: Meters, y: Meters, theta: Radians) -> Self {
        Self { x, y, theta }
    }

    #[inline]
    pub fn distance_to(self, other: Self) -> Meters {
        Meters(libm::hypot(self.x.0 - other.x.0, self.y.0 - other.y.0))
    }
}

/// Full 3D robot pose in world/odom frame.
#[derive(Copy, Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Pose3D {
    pub position: Vec3,
    pub orientation: OrientationRpy,
}

impl Pose3D {
    #[inline]
    pub const fn new(position: Vec3, orientation: OrientationRpy) -> Self {
        Self {
            position,
            orientation,
        }
    }

    #[inline]
    pub fn to_pose2d(self) -> Pose2D {
        Pose2D {
            x: Meters(self.position.x),
            y: Meters(self.position.y),
            theta: self.orientation.yaw,
        }
    }
}

/// Planar body-frame velocity command or measurement.
#[derive(Copy, Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Twist {
    pub linear_x: MetersPerSecond,
    pub linear_y: MetersPerSecond,
    pub angular_z: RadiansPerSecond,
}

impl Twist {
    pub const ZERO: Self = Self {
        linear_x: MetersPerSecond(0.0),
        linear_y: MetersPerSecond(0.0),
        angular_z: RadiansPerSecond(0.0),
    };

    #[inline]
    pub const fn new(
        linear_x: MetersPerSecond,
        linear_y: MetersPerSecond,
        angular_z: RadiansPerSecond,
    ) -> Self {
        Self {
            linear_x,
            linear_y,
            angular_z,
        }
    }

    #[inline]
    pub fn is_finite(self) -> bool {
        self.linear_x.is_finite() && self.linear_y.is_finite() && self.angular_z.is_finite()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn normalize_angle_handles_boundaries() {
        let eps = 1e-9;
        assert!((normalize_angle(Radians(0.0)).as_f64() - 0.0).abs() < eps);
        assert!((normalize_angle(Radians(PI)).as_f64().abs() - PI).abs() < eps);
        assert!((normalize_angle(Radians(-PI)).as_f64().abs() - PI).abs() < eps);
        assert!((normalize_angle(Radians(3.0 * PI)).as_f64().abs() - PI).abs() < eps);
        assert!((normalize_angle(Radians(-3.0 * PI)).as_f64().abs() - PI).abs() < eps);
        assert!((normalize_angle(Radians(2.5 * PI)).as_f64() - 0.5 * PI).abs() < eps);
        assert!((normalize_angle(Radians(-2.5 * PI)).as_f64() + 0.5 * PI).abs() < eps);
    }

    #[test]
    fn vector_and_pose_helpers() {
        let a = Vec2::new(0.0, 0.0);
        let b = Vec2::new(3.0, 4.0);
        assert!((a.distance_to(b) - 5.0).abs() < 1e-9);
        let v3 = Vec3::new(1.0, 2.0, 2.0);
        assert!((v3.norm() - 3.0).abs() < 1e-9);
        let p3 = Pose3D::new(
            v3,
            OrientationRpy::new(Radians(0.1), Radians(0.2), Radians(0.5)),
        );
        let p2 = p3.to_pose2d();
        assert_eq!(p2.x.as_f64(), 1.0);
        assert_eq!(p2.y.as_f64(), 2.0);
        assert_eq!(p2.theta.as_f64(), 0.5);
    }
}
