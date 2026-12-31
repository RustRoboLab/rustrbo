//! PID regulator with anti-windup and slew-rate limiter for System 0 loops.

use rustrbo_core::units::Seconds;
use serde::{Deserialize, Serialize};

/// Configuration gains and saturation bounds for a PID controller.
#[derive(Copy, Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct PidParams {
    pub kp: f64,
    pub ki: f64,
    pub kd: f64,
    pub integral_limit: f64,
    pub output_limit: f64,
}

impl PidParams {
    pub const fn new(kp: f64, ki: f64, kd: f64, integral_limit: f64, output_limit: f64) -> Self {
        Self {
            kp,
            ki,
            kd,
            integral_limit,
            output_limit,
        }
    }
}

/// Deterministic PID controller with symmetric integral clamping (anti-windup).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct PidController {
    params: PidParams,
    integral: f64,
    prev_error: Option<f64>,
}

impl PidController {
    pub const fn new(params: PidParams) -> Self {
        Self {
            params,
            integral: 0.0,
            prev_error: None,
        }
    }

    /// Computes control output for `setpoint - measured` over timestep `dt`.
    ///
    /// Returns `0.0` if inputs are non-finite or `dt <= 0`.
    pub fn update(&mut self, setpoint: f64, measured: f64, dt: Seconds) -> f64 {
        let dt_s = dt.as_f64();
        if !setpoint.is_finite() || !measured.is_finite() || !dt_s.is_finite() || dt_s <= 0.0 {
            return 0.0;
        }

        let error = setpoint - measured;
        let p = self.params.kp * error;

        let i_limit = libm::fabs(self.params.integral_limit);
        let new_integral = (self.integral + error * dt_s).clamp(-i_limit, i_limit);
        self.integral = new_integral;
        let i = self.params.ki * self.integral;

        let derivative = match self.prev_error {
            Some(prev) => (error - prev) / dt_s,
            None => 0.0,
        };
        self.prev_error = Some(error);
        let d = self.params.kd * derivative;

        let out_limit = libm::fabs(self.params.output_limit);
        (p + i + d).clamp(-out_limit, out_limit)
    }

    /// Clears accumulated integral and derivative state.
    pub fn reset(&mut self) {
        self.integral = 0.0;
        self.prev_error = None;
    }

    #[inline]
    pub const fn integral(&self) -> f64 {
        self.integral
    }
}

/// Limits the maximum rate of change of a scalar command (`|du/dt| <= max_rate`).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SlewRateLimiter {
    max_rate: f64,
    current: f64,
}

impl SlewRateLimiter {
    pub const fn new(max_rate: f64, initial: f64) -> Self {
        Self {
            max_rate: if max_rate < 0.0 { 0.0 } else { max_rate },
            current: initial,
        }
    }

    /// Steps the limited value toward `target` over timestep `dt`.
    pub fn update(&mut self, target: f64, dt: Seconds) -> f64 {
        let dt_s = dt.as_f64();
        if !target.is_finite() || !dt_s.is_finite() || dt_s <= 0.0 {
            return self.current;
        }
        let max_delta = self.max_rate * dt_s;
        let delta = (target - self.current).clamp(-max_delta, max_delta);
        self.current += delta;
        self.current
    }

    #[inline]
    pub const fn current(&self) -> f64 {
        self.current
    }

    pub fn reset(&mut self, value: f64) {
        self.current = if value.is_finite() { value } else { 0.0 };
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pid_converges_on_first_order_plant() {
        let mut pid = PidController::new(PidParams::new(4.0, 2.0, 0.05, 5.0, 10.0));
        let dt = Seconds::new(0.02);
        let mut vel = 0.0;
        let target = 1.5;

        for _ in 0..200 {
            let u = pid.update(target, vel, dt);
            vel += (u - 0.5 * vel) * dt.as_f64();
        }
        assert!(libm::fabs(vel - target) < 0.05, "vel={vel} target={target}");
    }

    #[test]
    fn pid_anti_windup_clamps_integral() {
        let mut pid = PidController::new(PidParams::new(1.0, 2.0, 0.0, 0.5, 5.0));
        let dt = Seconds::new(0.1);
        for _ in 0..50 {
            let _ = pid.update(100.0, 0.0, dt);
        }
        assert!(libm::fabs(pid.integral() - 0.5) < 1e-9);
        assert!(libm::fabs(pid.update(100.0, 0.0, dt) - 5.0) < 1e-9);

        pid.reset();
        assert_eq!(pid.integral(), 0.0);
    }

    #[test]
    fn slew_rate_limiter_enforces_max_accel() {
        let mut limiter = SlewRateLimiter::new(2.0, 0.0);
        let dt = Seconds::new(0.1);
        assert!((limiter.update(5.0, dt) - 0.2).abs() < 1e-9);
        assert!((limiter.update(5.0, dt) - 0.4).abs() < 1e-9);
        assert!((limiter.update(-5.0, dt) - 0.2).abs() < 1e-9);
    }
}
