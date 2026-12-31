//! Advanced `#![no_std]` quadruped dynamics:
//! - Zero-impact raised-cosine swing trajectories (`z'(0) = z'(1) = 0`)
//! - IMU roll/pitch PD `BodyBalanceController` adjusting per-leg virtual ground heights
//! - `StairContactAdapter` handling early touchdown (raised step) and late contact (drop-off)

use core::f64::consts::PI;

use crate::quadruped::QuadrupedGeometry;
use rustrbo_core::geometry::{OrientationRpy, Vec3};
use rustrbo_core::locomotion::{FootContact, LegId, NUM_LEGS};
use rustrbo_core::units::{Meters, Radians, Seconds};
use serde::{Deserialize, Serialize};

/// Computes a smooth zero-impact swing vertical clearance `z(s)` for normalized progress `s ∈ [0, 1]`.
///
/// Guarantees `z(0) = z(1) = 0`, peak `z(0.5) = step_height`, and zero vertical velocity at
/// lift-off and touchdown (`z'(0) = z'(1) = 0`).
#[inline]
pub fn zero_impact_swing_z(s: f64, step_height: Meters) -> f64 {
    let sc = s.clamp(0.0, 1.0);
    let h = step_height.as_f64().max(0.0);
    0.5 * h * (1.0 - libm::cos(2.0 * PI * sc))
}

/// Exact analytical vertical velocity `dz/dt` of `zero_impact_swing_z`.
#[inline]
pub fn zero_impact_swing_vz(s: f64, step_height: Meters, swing_duration: Seconds) -> f64 {
    let dur = swing_duration.as_f64();
    if !dur.is_finite() || dur <= 1e-6 {
        return 0.0;
    }
    let sc = s.clamp(0.0, 1.0);
    let h = step_height.as_f64().max(0.0);
    (PI * h * libm::sin(2.0 * PI * sc)) / dur
}

/// Smooth cycloid horizontal progression blend `b(s) ∈ [0, 1]` with `b'(0) = b'(1) = 0`.
#[inline]
pub fn zero_impact_horizontal_blend(s: f64) -> f64 {
    let sc = s.clamp(0.0, 1.0);
    sc - libm::sin(2.0 * PI * sc) / (2.0 * PI)
}

/// PD attitude stabilization gains for `BodyBalanceController`.
#[derive(Copy, Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct BalanceGains {
    pub kp_roll: f64,
    pub kd_roll: f64,
    pub kp_pitch: f64,
    pub kd_pitch: f64,
    pub max_leg_offset: Meters,
}

impl Default for BalanceGains {
    fn default() -> Self {
        Self {
            kp_roll: 0.9,
            kd_roll: 0.08,
            kp_pitch: 0.9,
            kd_pitch: 0.08,
            max_leg_offset: Meters::new(0.06),
        }
    }
}

/// Allocation-free IMU roll/pitch PD stabilizer adjusting per-leg virtual foot heights.
#[derive(Copy, Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct BodyBalanceController {
    gains: BalanceGains,
}

impl BodyBalanceController {
    pub const fn new(gains: BalanceGains) -> Self {
        Self { gains }
    }

    #[inline]
    pub const fn gains(&self) -> &BalanceGains {
        &self.gains
    }

    /// Computes per-leg vertical foot offsets (`[FL, FR, RL, RR]`) in meters to drive
    /// measured IMU roll/pitch toward `(target_roll, target_pitch)` with gyro damping.
    pub fn compute_leg_height_offsets(
        &self,
        measured: OrientationRpy,
        gyro: Vec3,
        target_roll: Radians,
        target_pitch: Radians,
        geom: &QuadrupedGeometry,
    ) -> [Meters; NUM_LEGS] {
        let mut out = [Meters::new(0.0); NUM_LEGS];
        if !measured.roll.is_finite()
            || !measured.pitch.is_finite()
            || !target_roll.is_finite()
            || !target_pitch.is_finite()
            || !gyro.x.is_finite()
            || !gyro.y.is_finite()
        {
            return out;
        }

        let roll_err = target_roll.as_f64() - measured.roll.as_f64();
        let pitch_err = target_pitch.as_f64() - measured.pitch.as_f64();

        let roll_corr = self.gains.kp_roll * roll_err - self.gains.kd_roll * gyro.x;
        let pitch_corr = self.gains.kp_pitch * pitch_err - self.gains.kd_pitch * gyro.y;

        let half_len = 0.5 * geom.body_length.as_f64();
        let half_wid = 0.5 * geom.body_width.as_f64();
        let limit = libm::fabs(self.gains.max_leg_offset.as_f64());

        for leg in LegId::ALL {
            let side = match leg {
                LegId::FrontLeft | LegId::RearLeft => 1.0,
                LegId::FrontRight | LegId::RearRight => -1.0,
            };
            let lon = match leg {
                LegId::FrontLeft | LegId::FrontRight => 1.0,
                LegId::RearLeft | LegId::RearRight => -1.0,
            };
            // Positive roll correction lifts left foot relative to hip / lowers right foot;
            // positive pitch correction lifts front feet relative to hip / lowers rear feet.
            let dz =
                (side * half_wid * roll_corr + lon * half_len * pitch_corr).clamp(-limit, limit);
            if let Some(slot) = out.get_mut(leg.index()) {
                *slot = Meters::new(dz);
            }
        }
        out
    }
}

/// Parameters controlling early-touchdown and late-contact stair adaptation.
#[derive(Copy, Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ContactAdaptationConfig {
    /// Minimum normalized swing progress before a contact triggers early touchdown.
    pub min_swing_fraction_for_touchdown: f64,
    /// Normal force threshold confirming real ground contact rather than sensor noise.
    pub contact_force_threshold_n: f32,
    /// Downward extension speed (m/s) when a stance leg misses the expected floor.
    pub late_contact_extension_rate_mps: f64,
    /// Maximum vertical offset magnitude (m) applied by contact adaptation.
    pub max_offset: Meters,
    /// First-order decay rate (1/s) returning adapted offsets toward zero on flat ground.
    pub offset_decay_rate: f64,
}

impl Default for ContactAdaptationConfig {
    fn default() -> Self {
        Self {
            min_swing_fraction_for_touchdown: 0.50,
            contact_force_threshold_n: 8.0,
            late_contact_extension_rate_mps: 0.12,
            max_offset: Meters::new(0.08),
            offset_decay_rate: 1.5,
        }
    }
}

/// Per-leg contact adaptation state.
#[derive(Copy, Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct LegContactAdaptState {
    pub z_offset: Meters,
    pub early_touchdown_latched: bool,
    pub late_contact_active: bool,
}

impl Default for LegContactAdaptState {
    fn default() -> Self {
        Self {
            z_offset: Meters::new(0.0),
            early_touchdown_latched: false,
            late_contact_active: false,
        }
    }
}

/// Allocation-free stair contact adapter tracking early touchdowns and late contacts per leg.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct StairContactAdapter {
    config: ContactAdaptationConfig,
    legs: [LegContactAdaptState; NUM_LEGS],
}

impl StairContactAdapter {
    pub const fn new(config: ContactAdaptationConfig) -> Self {
        Self {
            config,
            legs: [LegContactAdaptState {
                z_offset: Meters::new(0.0),
                early_touchdown_latched: false,
                late_contact_active: false,
            }; NUM_LEGS],
        }
    }

    pub fn reset(&mut self) {
        self.legs = [LegContactAdaptState::default(); NUM_LEGS];
    }

    pub fn leg_state(&self, leg: LegId) -> LegContactAdaptState {
        self.legs.get(leg.index()).copied().unwrap_or_default()
    }

    /// Updates contact adaptation for one leg and returns the vertical foot offset `dz` (m).
    ///
    /// - During swing (`in_swing = true`), strong contact past `min_swing_fraction_for_touchdown`
    ///   latches early touchdown at `swing_clearance_offset` (positive `dz`, stepping up onto a riser).
    /// - During stance (`in_swing = false`), missing contact extends the foot downward (negative `dz`)
    ///   until the step/floor is detected.
    pub fn update(
        &mut self,
        leg: LegId,
        in_swing: bool,
        swing_progress: f64,
        contact: FootContact,
        swing_clearance_offset: Meters,
        dt: Seconds,
    ) -> Meters {
        let dt_s = dt.as_f64();
        let Some(state) = self.legs.get_mut(leg.index()) else {
            return Meters::new(0.0);
        };
        if !dt_s.is_finite() || dt_s <= 0.0 {
            return state.z_offset;
        }

        let max_off = libm::fabs(self.config.max_offset.as_f64());
        let has_contact = contact.in_contact
            && contact.normal_force_n.is_finite()
            && contact.normal_force_n >= self.config.contact_force_threshold_n;

        if in_swing {
            state.late_contact_active = false;
            if swing_progress < self.config.min_swing_fraction_for_touchdown {
                state.early_touchdown_latched = false;
            } else if has_contact && !state.early_touchdown_latched {
                state.early_touchdown_latched = true;
                state.z_offset =
                    Meters::new(swing_clearance_offset.as_f64().clamp(-max_off, max_off));
            }
        } else {
            // Stance phase.
            if !has_contact {
                state.late_contact_active = true;
                let next =
                    state.z_offset.as_f64() - self.config.late_contact_extension_rate_mps * dt_s;
                state.z_offset = Meters::new(next.clamp(-max_off, max_off));
            } else {
                state.late_contact_active = false;
                let decay = (self.config.offset_decay_rate * dt_s).clamp(0.0, 1.0);
                let next = state.z_offset.as_f64() * (1.0 - decay);
                state.z_offset = Meters::new(next.clamp(-max_off, max_off));
            }
        }

        state.z_offset
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn zero_impact_swing_has_zero_endpoint_velocities_and_peak_clearance() {
        let h = Meters::new(0.16);
        let dur = Seconds::new(0.25);
        assert!(zero_impact_swing_z(0.0, h).abs() < 1e-12);
        assert!(zero_impact_swing_z(1.0, h).abs() < 1e-12);
        assert!((zero_impact_swing_z(0.5, h) - 0.16).abs() < 1e-12);

        assert!(zero_impact_swing_vz(0.0, h, dur).abs() < 1e-12);
        assert!(zero_impact_swing_vz(1.0, h, dur).abs() < 1e-12);
        assert!(zero_impact_swing_vz(0.25, h, dur) > 0.0);
        assert!(zero_impact_swing_vz(0.75, h, dur) < 0.0);

        assert!(zero_impact_horizontal_blend(0.0).abs() < 1e-12);
        assert!((zero_impact_horizontal_blend(1.0) - 1.0).abs() < 1e-12);
    }

    #[test]
    fn body_balance_controller_opposes_roll_and_pitch_disturbances() {
        let geom = QuadrupedGeometry::default();
        let ctrl = BodyBalanceController::new(BalanceGains::default());

        // Tilted nose-down (negative pitch), zero target -> positive pitch_err -> lift front, lower rear.
        let offsets = ctrl.compute_leg_height_offsets(
            OrientationRpy::new(Radians::new(0.0), Radians::new(-0.2), Radians::new(0.0)),
            Vec3::default(),
            Radians::new(0.0),
            Radians::new(0.0),
            &geom,
        );
        assert!(offsets[LegId::FrontLeft.index()].as_f64() > 0.0);
        assert!(offsets[LegId::FrontRight.index()].as_f64() > 0.0);
        assert!(offsets[LegId::RearLeft.index()].as_f64() < 0.0);
        assert!(offsets[LegId::RearRight.index()].as_f64() < 0.0);

        // Extreme roll clamps to max_leg_offset.
        let clamped = ctrl.compute_leg_height_offsets(
            OrientationRpy::new(Radians::new(2.0), Radians::new(0.0), Radians::new(0.0)),
            Vec3::default(),
            Radians::new(0.0),
            Radians::new(0.0),
            &geom,
        );
        let limit = ctrl.gains().max_leg_offset.as_f64();
        assert!((clamped[LegId::FrontLeft.index()].as_f64() + limit).abs() < 1e-9);
        assert!((clamped[LegId::FrontRight.index()].as_f64() - limit).abs() < 1e-9);
    }

    #[test]
    fn stair_contact_adapter_handles_early_touchdown_and_late_contact() {
        let mut adapter = StairContactAdapter::new(ContactAdaptationConfig::default());
        let dt = Seconds::new(0.02);

        // Noise hit early in swing (progress = 0.2) must be ignored.
        let hit = FootContact {
            leg: LegId::FrontLeft,
            in_contact: true,
            normal_force_n: 25.0,
        };
        let dz0 = adapter.update(LegId::FrontLeft, true, 0.2, hit, Meters::new(0.07), dt);
        assert_eq!(dz0.as_f64(), 0.0);
        assert!(!adapter.leg_state(LegId::FrontLeft).early_touchdown_latched);

        // Strong hit late in swing (progress = 0.75) latches raised step height.
        let dz1 = adapter.update(LegId::FrontLeft, true, 0.75, hit, Meters::new(0.06), dt);
        assert!((dz1.as_f64() - 0.06).abs() < 1e-9);
        assert!(adapter.leg_state(LegId::FrontLeft).early_touchdown_latched);

        // Missing contact during stance extends foot downward toward drop-off/step.
        let no_hit = FootContact {
            leg: LegId::FrontRight,
            in_contact: false,
            normal_force_n: 0.0,
        };
        let dz2 = adapter.update(LegId::FrontRight, false, 0.0, no_hit, Meters::new(0.0), dt);
        assert!(dz2.as_f64() < 0.0);
        assert!(adapter.leg_state(LegId::FrontRight).late_contact_active);

        // Once contact returns in stance, offset decays smoothly toward zero.
        let fl_after = adapter.update(LegId::FrontLeft, false, 0.0, hit, Meters::new(0.0), dt);
        assert!(fl_after.as_f64() < dz1.as_f64() && fl_after.as_f64() > 0.0);
    }
}
