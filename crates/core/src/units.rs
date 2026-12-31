//! Strongly-typed SI unit newtypes to prevent unit confusion at compile time.

use core::ops::{Add, Neg, Sub};
use serde::{Deserialize, Serialize};

macro_rules! define_f64_unit {
    ($(#[$doc:meta])* $name:ident) => {
        $(#[$doc])*
        #[derive(Copy, Clone, Debug, Default, PartialEq, PartialOrd, Serialize, Deserialize)]
        #[serde(transparent)]
        pub struct $name(pub f64);

        impl $name {
            #[inline]
            pub const fn new(value: f64) -> Self {
                Self(value)
            }

            #[inline]
            pub const fn as_f64(self) -> f64 {
                self.0
            }

            #[inline]
            pub fn is_finite(self) -> bool {
                self.0.is_finite()
            }

            #[inline]
            pub fn abs(self) -> Self {
                Self(libm::fabs(self.0))
            }

            #[inline]
            pub fn clamp_abs(self, max_abs: Self) -> Self {
                let limit = libm::fabs(max_abs.0);
                if self.0 > limit {
                    Self(limit)
                } else if self.0 < -limit {
                    Self(-limit)
                } else {
                    self
                }
            }
        }

        impl Add for $name {
            type Output = Self;
            #[inline]
            fn add(self, rhs: Self) -> Self::Output {
                Self(self.0 + rhs.0)
            }
        }

        impl Sub for $name {
            type Output = Self;
            #[inline]
            fn sub(self, rhs: Self) -> Self::Output {
                Self(self.0 - rhs.0)
            }
        }

        impl Neg for $name {
            type Output = Self;
            #[inline]
            fn neg(self) -> Self::Output {
                Self(-self.0)
            }
        }
    };
}

define_f64_unit!(
    /// Linear distance in meters (m).
    Meters
);
define_f64_unit!(
    /// Angle in radians (rad).
    Radians
);
define_f64_unit!(
    /// Linear velocity in meters per second (m/s).
    MetersPerSecond
);
define_f64_unit!(
    /// Angular velocity in radians per second (rad/s).
    RadiansPerSecond
);
define_f64_unit!(
    /// Linear acceleration in meters per second squared (m/s²).
    MetersPerSecondSq
);
define_f64_unit!(
    /// Torque in newton-meters (N·m).
    NewtonMeters
);
define_f64_unit!(
    /// Electrical potential in volts (V).
    Volts
);
define_f64_unit!(
    /// Electrical current in amperes (A).
    Amperes
);
define_f64_unit!(
    /// Duration or timestep in seconds (s).
    Seconds
);

/// Monotonic timestamp in nanoseconds (ns).
#[derive(
    Copy, Clone, Debug, Default, Eq, PartialEq, Ord, PartialOrd, Hash, Serialize, Deserialize,
)]
#[serde(transparent)]
pub struct TimestampNs(pub u64);

impl TimestampNs {
    pub const ZERO: Self = Self(0);

    #[inline]
    pub const fn new(ns: u64) -> Self {
        Self(ns)
    }

    #[inline]
    pub const fn from_millis(ms: u64) -> Self {
        Self(ms.saturating_mul(1_000_000))
    }

    #[inline]
    pub const fn from_secs(secs: u64) -> Self {
        Self(secs.saturating_mul(1_000_000_000))
    }

    #[inline]
    pub const fn as_u64(self) -> u64 {
        self.0
    }

    /// Returns elapsed milliseconds from `self` until `now`, saturating at 0 if `now < self`.
    #[inline]
    pub const fn elapsed_ms(self, now: Self) -> u64 {
        now.0.saturating_sub(self.0) / 1_000_000
    }

    /// Returns elapsed duration as `Seconds`, saturating at 0 if `now < self`.
    #[inline]
    pub fn elapsed_secs(self, now: Self) -> Seconds {
        let dt_ns = now.0.saturating_sub(self.0);
        Seconds(dt_ns as f64 * 1e-9)
    }

    #[inline]
    pub const fn saturating_add_ms(self, ms: u64) -> Self {
        Self(self.0.saturating_add(ms.saturating_mul(1_000_000)))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn unit_arithmetic_and_clamp() {
        let a = Meters::new(1.5);
        let b = Meters::new(2.0);
        assert_eq!((a + b).as_f64(), 3.5);
        assert_eq!((a - b).as_f64(), -0.5);
        assert_eq!((-a).as_f64(), -1.5);

        let v = MetersPerSecond::new(-5.0).clamp_abs(MetersPerSecond::new(2.5));
        assert_eq!(v.as_f64(), -2.5);
        let v_pos = MetersPerSecond::new(4.0).clamp_abs(MetersPerSecond::new(-2.5));
        assert_eq!(v_pos.as_f64(), 2.5);
        assert!(Meters::new(1.0).is_finite());
        assert!(!Meters::new(f64::NAN).is_finite());
    }

    #[test]
    fn timestamp_elapsed_and_saturation() {
        let t0 = TimestampNs::from_millis(100);
        let t1 = TimestampNs::from_millis(350);
        assert_eq!(t0.elapsed_ms(t1), 250);
        assert_eq!(t1.elapsed_ms(t0), 0);
        assert!((t0.elapsed_secs(t1).as_f64() - 0.25).abs() < 1e-9);
        assert_eq!(TimestampNs::from_secs(2).as_u64(), 2_000_000_000);
        assert_eq!(
            TimestampNs::new(u64::MAX).saturating_add_ms(10).as_u64(),
            u64::MAX
        );
    }
}
