//! Allocation-free `MockHardware` SIL backend for `DiffDrive` and `Quadruped` (flat & stairs).

use core::f64::consts::PI;

use rustrbo_core::geometry::{OrientationRpy, Pose3D, Twist, Vec2, Vec3, normalize_angle};
use rustrbo_core::locomotion::{
    ActuatorOutput, FootContact, JointId, JointRole, JointState, LegId, LocomotionMode,
    NUM_QUADRUPED_JOINTS, QuadrupedCommand, QuadrupedState, WheelCommand, WheelOdometry,
};
use rustrbo_core::sensors::{BatteryState, ImuSample, LaserScan};
use rustrbo_core::traits::{Actuator, CoreError};
use rustrbo_core::units::{
    Amperes, Meters, MetersPerSecond, NewtonMeters, Radians, RadiansPerSecond, Seconds,
    TimestampNs, Volts,
};
use serde::{Deserialize, Serialize};

pub const MAX_MOCK_OBSTACLES: usize = 16;
pub const MAX_DYNAMIC_OBSTACLES: usize = 8;

/// Axis-aligned 2D obstacle rectangle used for simulated LiDAR raycasting.
#[derive(Copy, Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct ObstacleRect {
    pub x_min: f64,
    pub y_min: f64,
    pub x_max: f64,
    pub y_max: f64,
}

impl ObstacleRect {
    pub const fn new(x_min: f64, y_min: f64, x_max: f64, y_max: f64) -> Self {
        Self {
            x_min,
            y_min,
            x_max,
            y_max,
        }
    }

    /// Returns ray hit distance in `[0, max_range]` using slab intersection.
    fn intersect_ray(&self, ox: f64, oy: f64, dx: f64, dy: f64, max_range: f64) -> Option<f64> {
        let mut t_min = 0.0_f64;
        let mut t_max = max_range;

        if libm::fabs(dx) < 1e-12 {
            if ox < self.x_min || ox > self.x_max {
                return None;
            }
        } else {
            let inv = 1.0 / dx;
            let mut t1 = (self.x_min - ox) * inv;
            let mut t2 = (self.x_max - ox) * inv;
            if t1 > t2 {
                core::mem::swap(&mut t1, &mut t2);
            }
            t_min = t_min.max(t1);
            t_max = t_max.min(t2);
            if t_min > t_max {
                return None;
            }
        }

        if libm::fabs(dy) < 1e-12 {
            if oy < self.y_min || oy > self.y_max {
                return None;
            }
        } else {
            let inv = 1.0 / dy;
            let mut t1 = (self.y_min - oy) * inv;
            let mut t2 = (self.y_max - oy) * inv;
            if t1 > t2 {
                core::mem::swap(&mut t1, &mut t2);
            }
            t_min = t_min.max(t1);
            t_max = t_max.min(t2);
            if t_min > t_max {
                return None;
            }
        }

        if t_min >= 0.0 && t_min <= max_range {
            Some(t_min)
        } else {
            None
        }
    }

    /// Exact Euclidean distance from point `pos` to this obstacle's AABB surface (`0.0` if inside).
    pub fn distance_to_point(&self, pos: Vec2) -> f64 {
        let dx = (pos.x - self.x_max).max(self.x_min - pos.x).max(0.0);
        let dy = (pos.y - self.y_max).max(self.y_min - pos.y).max(0.0);
        libm::hypot(dx, dy)
    }
}

/// Moving axis-aligned 2D obstacle bouncing deterministically inside `bounds`.
#[derive(Copy, Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct DynamicObstacle {
    pub rect: ObstacleRect,
    pub vx: MetersPerSecond,
    pub vy: MetersPerSecond,
    pub bounds: ObstacleRect,
}

impl DynamicObstacle {
    pub const fn new(
        rect: ObstacleRect,
        vx: MetersPerSecond,
        vy: MetersPerSecond,
        bounds: ObstacleRect,
    ) -> Self {
        Self {
            rect,
            vx,
            vy,
            bounds,
        }
    }

    /// Advances obstacle position by `dt`, reflecting cleanly off `bounds`.
    pub fn advance(&mut self, dt: Seconds) {
        let dt_s = dt.as_f64();
        if !dt_s.is_finite() || dt_s <= 0.0 {
            return;
        }
        let width = (self.rect.x_max - self.rect.x_min).max(0.0);
        let height = (self.rect.y_max - self.rect.y_min).max(0.0);

        let dx = self.vx.as_f64() * dt_s;
        let dy = self.vy.as_f64() * dt_s;
        self.rect.x_min += dx;
        self.rect.x_max += dx;
        self.rect.y_min += dy;
        self.rect.y_max += dy;

        if self.rect.x_min < self.bounds.x_min {
            self.rect.x_min = self.bounds.x_min;
            self.rect.x_max = self.bounds.x_min + width;
            self.vx = MetersPerSecond::new(libm::fabs(self.vx.as_f64()));
        } else if self.rect.x_max > self.bounds.x_max {
            self.rect.x_max = self.bounds.x_max;
            self.rect.x_min = self.bounds.x_max - width;
            self.vx = MetersPerSecond::new(-libm::fabs(self.vx.as_f64()));
        }

        if self.rect.y_min < self.bounds.y_min {
            self.rect.y_min = self.bounds.y_min;
            self.rect.y_max = self.bounds.y_min + height;
            self.vy = MetersPerSecond::new(libm::fabs(self.vy.as_f64()));
        } else if self.rect.y_max > self.bounds.y_max {
            self.rect.y_max = self.bounds.y_max;
            self.rect.y_min = self.bounds.y_max - height;
            self.vy = MetersPerSecond::new(-libm::fabs(self.vy.as_f64()));
        }
    }
}

/// Deterministic, bounded sensor noise parameters for reproducible SIL runs.
#[derive(Copy, Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SensorNoiseConfig {
    pub seed: u64,
    pub lidar_range_sigma: Meters,
    pub imu_angle_sigma: Radians,
    pub imu_gyro_sigma: RadiansPerSecond,
    pub wheel_vel_sigma: MetersPerSecond,
}

impl Default for SensorNoiseConfig {
    fn default() -> Self {
        Self {
            seed: 0x5EED_CAFE_1234_5678,
            lidar_range_sigma: Meters::new(0.0),
            imu_angle_sigma: Radians::new(0.0),
            imu_gyro_sigma: RadiansPerSecond::new(0.0),
            wheel_vel_sigma: MetersPerSecond::new(0.0),
        }
    }
}

#[inline]
const fn splitmix64(mut x: u64) -> u64 {
    x = x.wrapping_add(0x9E37_79B9_7F4A_7C15);
    x = (x ^ (x >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    x = (x ^ (x >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    x ^ (x >> 31)
}

/// Returns a deterministic zero-mean, bounded pseudo-Gaussian sample in `[-3.0, 3.0]`.
#[inline]
fn deterministic_noise(seed: u64, channel: u64, tick: u64) -> f64 {
    let base = seed
        ^ channel.wrapping_mul(0xD6E8_FEB8_6659_FD93)
        ^ tick.wrapping_mul(0xA076_1D64_78BD_642F);
    let r0 = splitmix64(base);
    let r1 = splitmix64(r0);
    let r2 = splitmix64(r1);
    let scale = 1.0 / ((u64::MAX >> 11) as f64 + 1.0);
    let u0 = ((r0 >> 11) as f64) * scale;
    let u1 = ((r1 >> 11) as f64) * scale;
    let u2 = ((r2 >> 11) as f64) * scale;
    2.0 * (u0 + u1 + u2 - 1.5)
}

/// Staircase elevation profile along `+X` for quadruped stair-climbing SIL tests.
#[derive(Copy, Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct StairProfile {
    pub start_x: f64,
    pub tread_depth: f64,
    pub riser_height: f64,
    pub num_steps: u8,
}

impl StairProfile {
    /// Ground elevation `z` (meters) at world position `x`.
    pub fn elevation_at(&self, x: f64) -> f64 {
        if x < self.start_x || self.tread_depth <= 0.0 {
            return 0.0;
        }
        let step_idx = libm::floor((x - self.start_x) / self.tread_depth) as i64 + 1;
        let clamped = step_idx.clamp(0, i64::from(self.num_steps));
        (clamped as f64) * self.riser_height
    }

    /// Average slope pitch angle in radians across the staircase.
    pub fn slope_pitch(&self) -> Radians {
        if self.tread_depth <= 0.0 {
            Radians::new(0.0)
        } else {
            Radians::new(libm::atan2(self.riser_height, self.tread_depth))
        }
    }
}

/// Configuration for `MockHardware`.
#[derive(Copy, Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct MockHardwareConfig {
    pub mode: LocomotionMode,
    pub track_width: Meters,
    pub nominal_body_height: Meters,
    pub battery_voltage: Volts,
    pub battery_current: Amperes,
    pub lidar_rays: u16,
    pub lidar_range_min: Meters,
    pub lidar_range_max: Meters,
}

impl Default for MockHardwareConfig {
    fn default() -> Self {
        Self {
            mode: LocomotionMode::Wheeled,
            track_width: Meters::new(0.30),
            nominal_body_height: Meters::new(0.28),
            battery_voltage: Volts::new(24.0),
            battery_current: Amperes::new(3.0),
            lidar_rays: 72,
            lidar_range_min: Meters::new(0.10),
            lidar_range_max: Meters::new(10.0),
        }
    }
}

/// Physics-lite, zero-alloc SIL hardware simulator implementing `Actuator`.
#[derive(Clone, Debug)]
pub struct MockHardware {
    config: MockHardwareConfig,
    pose: Pose3D,
    left_vel: f64,
    right_vel: f64,
    left_dist: f64,
    right_dist: f64,
    last_wheel_cmd: WheelCommand,
    last_quad_cmd: QuadrupedCommand,
    quad_state: QuadrupedState,
    battery: BatteryState,
    imu_orientation_override: Option<OrientationRpy>,
    lidar_enabled: bool,
    emergency_stopped: bool,
    obstacles: [ObstacleRect; MAX_MOCK_OBSTACLES],
    obstacle_count: usize,
    dynamic_obstacles: [DynamicObstacle; MAX_DYNAMIC_OBSTACLES],
    dynamic_obstacle_count: usize,
    noise: SensorNoiseConfig,
    step_counter: u64,
    quad_body_twist: Twist,
    quad_pitch_compensation: Radians,
    stairs: Option<StairProfile>,
    now: TimestampNs,
}

impl MockHardware {
    pub fn new(config: MockHardwareConfig) -> Self {
        let mut joints =
            [JointState::zeroed(JointId::new(LegId::FrontLeft, JointRole::HipAbduction));
                NUM_QUADRUPED_JOINTS];
        for (i, slot) in joints.iter_mut().enumerate() {
            if let Some(id) = JointId::from_motor_index(i as u8) {
                *slot = JointState::zeroed(id);
            }
        }
        let contacts = [
            FootContact {
                leg: LegId::FrontLeft,
                in_contact: true,
                normal_force_n: 34.0,
            },
            FootContact {
                leg: LegId::FrontRight,
                in_contact: true,
                normal_force_n: 34.0,
            },
            FootContact {
                leg: LegId::RearLeft,
                in_contact: true,
                normal_force_n: 34.0,
            },
            FootContact {
                leg: LegId::RearRight,
                in_contact: true,
                normal_force_n: 34.0,
            },
        ];

        Self {
            config,
            pose: Pose3D::new(
                Vec3::new(0.0, 0.0, config.nominal_body_height.as_f64()),
                OrientationRpy::default(),
            ),
            left_vel: 0.0,
            right_vel: 0.0,
            left_dist: 0.0,
            right_dist: 0.0,
            last_wheel_cmd: WheelCommand::stop(TimestampNs::ZERO),
            last_quad_cmd: QuadrupedCommand::zero_torque(TimestampNs::ZERO),
            quad_state: QuadrupedState {
                timestamp: TimestampNs::ZERO,
                joints,
                contacts,
            },
            battery: BatteryState {
                timestamp: TimestampNs::ZERO,
                voltage: config.battery_voltage,
                current: config.battery_current,
                state_of_charge: 1.0,
            },
            imu_orientation_override: None,
            lidar_enabled: true,
            emergency_stopped: false,
            obstacles: [ObstacleRect::default(); MAX_MOCK_OBSTACLES],
            obstacle_count: 0,
            dynamic_obstacles: [DynamicObstacle::default(); MAX_DYNAMIC_OBSTACLES],
            dynamic_obstacle_count: 0,
            noise: SensorNoiseConfig::default(),
            step_counter: 0,
            quad_body_twist: Twist::ZERO,
            quad_pitch_compensation: Radians::new(0.0),
            stairs: None,
            now: TimestampNs::ZERO,
        }
    }

    pub fn add_obstacle(&mut self, rect: ObstacleRect) -> bool {
        if let Some(slot) = self.obstacles.get_mut(self.obstacle_count) {
            *slot = rect;
            self.obstacle_count = self.obstacle_count.saturating_add(1);
            true
        } else {
            false
        }
    }

    pub fn add_dynamic_obstacle(&mut self, obs: DynamicObstacle) -> bool {
        if let Some(slot) = self.dynamic_obstacles.get_mut(self.dynamic_obstacle_count) {
            *slot = obs;
            self.dynamic_obstacle_count = self.dynamic_obstacle_count.saturating_add(1);
            true
        } else {
            false
        }
    }

    pub fn static_obstacles(&self) -> &[ObstacleRect] {
        self.obstacles.get(..self.obstacle_count).unwrap_or(&[])
    }

    pub fn dynamic_obstacles(&self) -> &[DynamicObstacle] {
        self.dynamic_obstacles
            .get(..self.dynamic_obstacle_count)
            .unwrap_or(&[])
    }

    pub fn set_noise(&mut self, noise: SensorNoiseConfig) {
        self.noise = noise;
    }

    pub fn set_quadruped_body_twist(&mut self, twist: Twist) {
        self.quad_body_twist = twist;
    }

    pub fn set_quadruped_pitch_compensation(&mut self, comp: Radians) {
        self.quad_pitch_compensation = comp;
    }

    /// Computes exact minimum surface distance from `pos` to any static or dynamic obstacle.
    pub fn min_obstacle_clearance(&self, pos: Vec2) -> Meters {
        let mut best = f64::INFINITY;
        for obs in self.static_obstacles() {
            let d = obs.distance_to_point(pos);
            if d < best {
                best = d;
            }
        }
        for obs in self.dynamic_obstacles() {
            let d = obs.rect.distance_to_point(pos);
            if d < best {
                best = d;
            }
        }
        Meters::new(best)
    }

    pub fn set_stairs(&mut self, stairs: StairProfile) {
        self.stairs = Some(stairs);
    }

    pub fn set_lidar_enabled(&mut self, enabled: bool) {
        self.lidar_enabled = enabled;
    }

    pub fn set_battery(&mut self, battery: BatteryState) {
        self.battery = battery;
    }

    pub fn set_imu_orientation_override(&mut self, orient: Option<OrientationRpy>) {
        self.imu_orientation_override = orient;
    }

    pub fn clear_emergency_stop(&mut self) {
        self.emergency_stopped = false;
    }

    #[inline]
    pub const fn is_emergency_stopped(&self) -> bool {
        self.emergency_stopped
    }

    #[inline]
    pub const fn ground_pose(&self) -> Pose3D {
        self.pose
    }

    #[inline]
    pub const fn last_wheel_command(&self) -> WheelCommand {
        self.last_wheel_cmd
    }

    #[inline]
    pub const fn last_quadruped_command(&self) -> &QuadrupedCommand {
        &self.last_quad_cmd
    }

    /// Advances the simulated robot kinematics and sensor timestamps by `dt`.
    pub fn step(&mut self, dt: Seconds, now: TimestampNs) {
        self.now = now;
        let dt_s = dt.as_f64();
        if !dt_s.is_finite() || dt_s <= 0.0 {
            return;
        }

        if self.emergency_stopped {
            self.left_vel = 0.0;
            self.right_vel = 0.0;
            self.quad_body_twist = Twist::ZERO;
        }

        self.step_counter = self.step_counter.saturating_add(1);
        if let Some(slice) = self
            .dynamic_obstacles
            .get_mut(..self.dynamic_obstacle_count)
        {
            for obs in slice {
                obs.advance(dt);
            }
        }

        match self.config.mode {
            LocomotionMode::Wheeled => {
                let track = self.config.track_width.as_f64().max(1e-6);
                let dl = self.left_vel * dt_s;
                let dr = self.right_vel * dt_s;
                self.left_dist += dl;
                self.right_dist += dr;

                let ds = 0.5 * (dl + dr);
                let dtheta = (dr - dl) / track;
                let mid = self.pose.orientation.yaw.as_f64() + 0.5 * dtheta;
                self.pose.position.x += ds * libm::cos(mid);
                self.pose.position.y += ds * libm::sin(mid);
                self.pose.orientation.yaw =
                    normalize_angle(Radians::new(self.pose.orientation.yaw.as_f64() + dtheta));
            }
            LocomotionMode::Quadruped => {
                self.quad_state.timestamp = now;
                let yaw = self.pose.orientation.yaw.as_f64();
                let vx = self.quad_body_twist.linear_x.as_f64();
                let vy = self.quad_body_twist.linear_y.as_f64();
                let wz = self.quad_body_twist.angular_z.as_f64();
                if vx.is_finite() && vy.is_finite() && wz.is_finite() {
                    self.pose.position.x += (libm::cos(yaw) * vx - libm::sin(yaw) * vy) * dt_s;
                    self.pose.position.y += (libm::sin(yaw) * vx + libm::cos(yaw) * vy) * dt_s;
                    self.pose.orientation.yaw = normalize_angle(Radians::new(yaw + wz * dt_s));
                }
                let alpha = (dt_s * 12.0).clamp(0.0, 1.0);
                for i in 0..NUM_QUADRUPED_JOINTS {
                    if let (Some(j), Some(cmd)) = (
                        self.quad_state.joints.get_mut(i),
                        self.last_quad_cmd.joints.get(i),
                    ) {
                        if self.emergency_stopped {
                            j.velocity = RadiansPerSecond::new(0.0);
                            j.torque = NewtonMeters::new(0.0);
                        } else {
                            let err = cmd.target_position.as_f64() - j.position.as_f64();
                            j.position = Radians::new(j.position.as_f64() + err * alpha);
                            j.velocity = RadiansPerSecond::new(err / dt_s);
                            j.torque = cmd.feedforward_torque;
                        }
                    }
                }
                if let Some(stairs) = self.stairs {
                    let ground_z = stairs.elevation_at(self.pose.position.x);
                    self.pose.position.z = ground_z + self.config.nominal_body_height.as_f64();
                    let comp = self.quad_pitch_compensation.as_f64();
                    if self.pose.position.x >= stairs.start_x
                        && self.pose.position.x
                            <= stairs.start_x + (stairs.num_steps as f64) * stairs.tread_depth
                    {
                        self.pose.orientation.pitch =
                            Radians::new(stairs.slope_pitch().as_f64() - comp);
                    } else {
                        self.pose.orientation.pitch = Radians::new(-comp);
                    }
                }
            }
        }

        self.battery.timestamp = now;
    }

    pub fn read_imu(&self) -> ImuSample {
        let base_orient = self
            .imu_orientation_override
            .unwrap_or(self.pose.orientation);
        let angle_sigma = self.noise.imu_angle_sigma.as_f64();
        let gyro_sigma = self.noise.imu_gyro_sigma.as_f64();
        let tick = self.step_counter;

        let orient = if angle_sigma > 0.0 {
            OrientationRpy::new(
                Radians::new(
                    base_orient.roll.as_f64()
                        + angle_sigma * deterministic_noise(self.noise.seed, 10, tick),
                ),
                Radians::new(
                    base_orient.pitch.as_f64()
                        + angle_sigma * deterministic_noise(self.noise.seed, 11, tick),
                ),
                normalize_angle(Radians::new(
                    base_orient.yaw.as_f64()
                        + angle_sigma * deterministic_noise(self.noise.seed, 12, tick),
                )),
            )
        } else {
            base_orient
        };

        let base_omega_z = match self.config.mode {
            LocomotionMode::Wheeled => {
                (self.right_vel - self.left_vel) / self.config.track_width.as_f64().max(1e-6)
            }
            LocomotionMode::Quadruped => self.quad_body_twist.angular_z.as_f64(),
        };
        let gyro = if gyro_sigma > 0.0 {
            Vec3::new(
                gyro_sigma * deterministic_noise(self.noise.seed, 13, tick),
                gyro_sigma * deterministic_noise(self.noise.seed, 14, tick),
                base_omega_z + gyro_sigma * deterministic_noise(self.noise.seed, 15, tick),
            )
        } else {
            Vec3::new(0.0, 0.0, base_omega_z)
        };

        ImuSample {
            timestamp: self.now,
            accel: Vec3::new(0.0, 0.0, 9.81),
            gyro,
            orientation: orient,
        }
    }

    pub fn read_wheel_odometry(&self) -> WheelOdometry {
        let sigma = self.noise.wheel_vel_sigma.as_f64();
        let tick = self.step_counter;
        let nl = if sigma > 0.0 {
            sigma * deterministic_noise(self.noise.seed, 20, tick)
        } else {
            0.0
        };
        let nr = if sigma > 0.0 {
            sigma * deterministic_noise(self.noise.seed, 21, tick)
        } else {
            0.0
        };
        WheelOdometry {
            timestamp: self.now,
            left_vel: MetersPerSecond::new(self.left_vel + nl),
            right_vel: MetersPerSecond::new(self.right_vel + nr),
            left_dist: Meters::new(self.left_dist),
            right_dist: Meters::new(self.right_dist),
        }
    }

    pub const fn read_quadruped_state(&self) -> QuadrupedState {
        self.quad_state
    }

    pub const fn read_battery(&self) -> BatteryState {
        self.battery
    }

    /// Generates a synthetic 2D `LaserScan` by raycasting against configured obstacles.
    pub fn read_lidar(&self) -> Result<LaserScan, CoreError> {
        if !self.lidar_enabled {
            return Err(CoreError::Timeout);
        }
        let rays = self.config.lidar_rays.clamp(4, 360) as usize;
        let angle_min = -PI;
        let angle_inc = (2.0 * PI) / (rays as f64);
        let range_max = self.config.lidar_range_max.as_f64();

        let mut scan = LaserScan::new(
            self.now,
            Radians::new(angle_min),
            Radians::new(angle_inc),
            self.config.lidar_range_min,
            self.config.lidar_range_max,
        );

        let ox = self.pose.position.x;
        let oy = self.pose.position.y;
        let yaw = self.pose.orientation.yaw.as_f64();
        let active_obstacles = self.static_obstacles();
        let dynamic_obstacles = self.dynamic_obstacles();
        let range_min = self.config.lidar_range_min.as_f64();
        let lidar_sigma = self.noise.lidar_range_sigma.as_f64();
        let tick = self.step_counter;

        for i in 0..rays {
            let world_angle = yaw + angle_min + angle_inc * (i as f64);
            let dx = libm::cos(world_angle);
            let dy = libm::sin(world_angle);
            let mut best = range_max;
            for obs in active_obstacles {
                if let Some(hit) = obs.intersect_ray(ox, oy, dx, dy, best) {
                    best = hit;
                }
            }
            for obs in dynamic_obstacles {
                if let Some(hit) = obs.rect.intersect_ray(ox, oy, dx, dy, best) {
                    best = hit;
                }
            }
            if best < range_max && lidar_sigma > 0.0 {
                let n = lidar_sigma * deterministic_noise(self.noise.seed, 1000 + (i as u64), tick);
                best = (best + n).clamp(range_min, range_max);
            }
            let _ = scan.push_range(best as f32);
        }
        Ok(scan)
    }
}

impl Actuator for MockHardware {
    type Command = ActuatorOutput;

    fn apply(&mut self, cmd: &Self::Command) -> Result<(), CoreError> {
        if self.emergency_stopped {
            return Err(CoreError::NotReady);
        }
        match cmd {
            ActuatorOutput::Wheels(w) => {
                if !w.left_vel.is_finite() || !w.right_vel.is_finite() {
                    return Err(CoreError::InvalidInput);
                }
                self.last_wheel_cmd = *w;
                self.left_vel = w.left_vel.as_f64();
                self.right_vel = w.right_vel.as_f64();
            }
            ActuatorOutput::Quadruped(q) => {
                self.last_quad_cmd = *q;
            }
        }
        Ok(())
    }

    fn emergency_stop(&mut self) -> Result<(), CoreError> {
        self.emergency_stopped = true;
        self.left_vel = 0.0;
        self.right_vel = 0.0;
        self.quad_body_twist = Twist::ZERO;
        self.last_wheel_cmd = WheelCommand::stop(self.now);
        self.last_quad_cmd = QuadrupedCommand::zero_torque(self.now);
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn mock_diffdrive_motion_and_lidar_raycast() {
        let mut hw = MockHardware::new(MockHardwareConfig::default());
        assert!(hw.add_obstacle(ObstacleRect::new(2.0, -0.5, 3.0, 0.5)));

        let scan0 = hw.read_lidar().expect("lidar on");
        let min0 = scan0.min_valid_range().expect("hit obstacle").as_f64();
        assert!((min0 - 2.0).abs() < 0.05, "expected ~2.0 m hit, got {min0}");

        let cmd = ActuatorOutput::Wheels(WheelCommand {
            timestamp: TimestampNs::from_millis(0),
            left_vel: MetersPerSecond::new(0.5),
            right_vel: MetersPerSecond::new(0.5),
        });
        hw.apply(&cmd).expect("apply");
        for i in 1..=20 {
            hw.step(Seconds::new(0.05), TimestampNs::from_millis(i * 50));
        }
        assert!((hw.ground_pose().position.x - 0.5).abs() < 1e-9);
        assert!((hw.read_wheel_odometry().left_dist.as_f64() - 0.5).abs() < 1e-9);

        let scan1 = hw.read_lidar().expect("lidar hit closer");
        let min1 = scan1.min_valid_range().expect("hit").as_f64();
        assert!((min1 - 1.5).abs() < 0.05, "expected ~1.5 m hit, got {min1}");

        // LiDAR dropout simulation
        hw.set_lidar_enabled(false);
        assert_eq!(hw.read_lidar(), Err(CoreError::Timeout));
    }

    #[test]
    fn mock_emergency_stop_halts_motion_and_blocks_apply() {
        let mut hw = MockHardware::new(MockHardwareConfig::default());
        hw.apply(&ActuatorOutput::Wheels(WheelCommand {
            timestamp: TimestampNs::from_millis(0),
            left_vel: MetersPerSecond::new(1.0),
            right_vel: MetersPerSecond::new(1.0),
        }))
        .expect("apply");
        hw.emergency_stop().expect("estop");
        assert!(hw.is_emergency_stopped());
        assert_eq!(
            hw.apply(&ActuatorOutput::Wheels(WheelCommand::stop(
                TimestampNs::from_millis(10)
            ))),
            Err(CoreError::NotReady)
        );
        hw.step(Seconds::new(0.5), TimestampNs::from_millis(500));
        assert_eq!(hw.ground_pose().position.x, 0.0);
    }

    #[test]
    fn mock_quadruped_stair_profile_elevates_body_and_pitch() {
        let mut hw = MockHardware::new(MockHardwareConfig {
            mode: LocomotionMode::Quadruped,
            ..MockHardwareConfig::default()
        });
        let stairs = StairProfile {
            start_x: 1.0,
            tread_depth: 0.30,
            riser_height: 0.16,
            num_steps: 4,
        };
        hw.set_stairs(stairs);
        assert_eq!(stairs.elevation_at(0.5), 0.0);
        assert!((stairs.elevation_at(1.1) - 0.16).abs() < 1e-9);
        assert!((stairs.elevation_at(1.5) - 0.32).abs() < 1e-9);
        assert!((stairs.elevation_at(5.0) - 0.64).abs() < 1e-9);

        let mut qcmd = QuadrupedCommand::zero_torque(TimestampNs::from_millis(10));
        qcmd.joints[1].target_position = Radians::new(0.5);
        hw.apply(&ActuatorOutput::Quadruped(qcmd))
            .expect("apply quad");
        hw.step(Seconds::new(0.05), TimestampNs::from_millis(50));
        assert!(hw.read_quadruped_state().joints[1].position.as_f64() > 0.1);
    }

    #[test]
    fn mock_dynamic_obstacle_moves_bounces_and_updates_lidar_rays() {
        let mut hw = MockHardware::new(MockHardwareConfig::default());
        let dyn_obs = DynamicObstacle::new(
            ObstacleRect::new(2.0, -0.25, 2.5, 0.25),
            MetersPerSecond::new(0.0),
            MetersPerSecond::new(1.0),
            ObstacleRect::new(1.8, -0.6, 2.7, 0.6),
        );
        assert!(hw.add_dynamic_obstacle(dyn_obs));

        // Initially directly ahead at x = 2.0 m.
        let s0 = hw.read_lidar().expect("lidar 0");
        let min0 = s0.min_valid_range().expect("hit").as_f64();
        assert!((min0 - 2.0).abs() < 0.05, "expected ~2.0 m, got {min0}");

        // Advance past upper bound y=0.6 so it clamps and reverses direction.
        for i in 1..=6 {
            hw.step(Seconds::new(0.1), TimestampNs::from_millis(i * 100));
        }
        let after = hw.dynamic_obstacles()[0];
        assert!(after.rect.y_max <= 0.6 + 1e-9);
        assert!(after.rect.y_min >= -0.6 - 1e-9);
        assert!(after.vy.as_f64() < 0.0, "expected bounce reversal");
        assert!(hw.min_obstacle_clearance(Vec2::new(0.0, 0.0)).as_f64() > 1.9);
    }

    #[test]
    fn mock_deterministic_sensor_noise_is_reproducible_and_bounded() {
        let cfg = MockHardwareConfig::default();
        let noise = SensorNoiseConfig {
            seed: 42,
            lidar_range_sigma: Meters::new(0.02),
            imu_angle_sigma: Radians::new(0.01),
            imu_gyro_sigma: RadiansPerSecond::new(0.03),
            wheel_vel_sigma: MetersPerSecond::new(0.01),
        };
        let mut a = MockHardware::new(cfg);
        let mut b = MockHardware::new(cfg);
        a.add_obstacle(ObstacleRect::new(2.0, -0.5, 2.5, 0.5));
        b.add_obstacle(ObstacleRect::new(2.0, -0.5, 2.5, 0.5));
        a.set_noise(noise);
        b.set_noise(noise);

        a.step(Seconds::new(0.05), TimestampNs::from_millis(50));
        b.step(Seconds::new(0.05), TimestampNs::from_millis(50));

        assert_eq!(a.read_imu(), b.read_imu());
        assert_eq!(a.read_wheel_odometry(), b.read_wheel_odometry());
        assert_eq!(a.read_lidar(), b.read_lidar());

        // Bounded within ±3 sigma around true values.
        let imu = a.read_imu();
        assert!(imu.orientation.roll.as_f64().abs() <= 0.03 + 1e-9);
        assert!(imu.orientation.pitch.as_f64().abs() <= 0.03 + 1e-9);
        assert!(imu.gyro.x.abs() <= 0.09 + 1e-9);
        assert!(a.read_wheel_odometry().left_vel.as_f64().abs() <= 0.03 + 1e-9);
        let hit = a
            .read_lidar()
            .expect("lidar")
            .min_valid_range()
            .expect("hit")
            .as_f64();
        assert!((hit - 2.0).abs() <= 0.06 + 1e-2);
    }
}
