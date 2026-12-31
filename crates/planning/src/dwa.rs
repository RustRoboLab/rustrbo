//! Dynamic Window Approach (DWA) local planner respecting acceleration limits.

use crate::grid::OccupancyGrid;
use rustrbo_core::geometry::{Pose2D, Twist, Vec2, normalize_angle};
use rustrbo_core::units::{Meters, MetersPerSecond, Radians, RadiansPerSecond, Seconds};
use serde::{Deserialize, Serialize};

/// Tunable dynamic bounds and scoring weights for `DwaPlanner`.
#[derive(Copy, Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct DwaConfig {
    pub max_linear_vel: MetersPerSecond,
    pub min_linear_vel: MetersPerSecond,
    pub max_angular_vel: RadiansPerSecond,
    pub max_linear_accel: f64,
    pub max_angular_accel: f64,
    pub linear_samples: usize,
    pub angular_samples: usize,
    pub predict_time: Seconds,
    pub sim_dt: Seconds,
    pub robot_radius: Meters,
    pub heading_weight: f64,
    pub clearance_weight: f64,
    pub velocity_weight: f64,
}

impl Default for DwaConfig {
    fn default() -> Self {
        Self {
            max_linear_vel: MetersPerSecond::new(1.0),
            min_linear_vel: MetersPerSecond::new(0.0),
            max_angular_vel: RadiansPerSecond::new(1.8),
            max_linear_accel: 1.5,
            max_angular_accel: 3.0,
            linear_samples: 7,
            angular_samples: 15,
            predict_time: Seconds::new(1.2),
            sim_dt: Seconds::new(0.1),
            robot_radius: Meters::new(0.25),
            heading_weight: 1.8,
            clearance_weight: 0.8,
            velocity_weight: 1.0,
        }
    }
}

/// Local trajectory planner selecting collision-free `(v, omega)` commands.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct DwaPlanner {
    config: DwaConfig,
}

impl DwaPlanner {
    pub const fn new(config: DwaConfig) -> Self {
        Self { config }
    }

    /// Computes the optimal dynamically feasible velocity command toward `goal`.
    ///
    /// Returns `Twist::ZERO` when no safe collision-free trajectory is available.
    pub fn compute_command(
        &self,
        pose: Pose2D,
        current_twist: Twist,
        goal: Vec2,
        grid: &OccupancyGrid,
        control_dt: Seconds,
    ) -> Twist {
        let c = &self.config;
        let dt_ctrl = control_dt.as_f64().max(1e-3);
        let sim_dt = c.sim_dt.as_f64().max(1e-3);
        let steps = (c.predict_time.as_f64() / sim_dt).max(1.0) as usize;

        // Dynamic window clipped by acceleration over control_dt.
        let v_min = current_twist
            .linear_x
            .as_f64()
            .sub_limit(c.max_linear_accel * dt_ctrl)
            .max(c.min_linear_vel.as_f64());
        let v_max = (current_twist.linear_x.as_f64() + c.max_linear_accel * dt_ctrl)
            .min(c.max_linear_vel.as_f64());
        let w_min = (current_twist.angular_z.as_f64() - c.max_angular_accel * dt_ctrl)
            .max(-c.max_angular_vel.as_f64());
        let w_max = (current_twist.angular_z.as_f64() + c.max_angular_accel * dt_ctrl)
            .min(c.max_angular_vel.as_f64());

        if v_min > v_max || w_min > w_max {
            return Twist::ZERO;
        }

        let v_count = c.linear_samples.max(2);
        let w_count = c.angular_samples.max(3);
        let mut best_score = f64::NEG_INFINITY;
        let mut best_twist = Twist::ZERO;
        let safe_margin = c.robot_radius.as_f64() + 0.35;
        let search_r = Meters::new(safe_margin + 0.25);
        let start_pos = Vec2::new(pose.x.as_f64(), pose.y.as_f64());
        let start_dist = start_pos.distance_to(goal);
        let max_reach = (c.max_linear_vel.as_f64() * c.predict_time.as_f64()).max(1e-6);

        for vi in 0..v_count {
            let v_frac = (vi as f64) / ((v_count - 1) as f64);
            let v = v_min + (v_max - v_min) * v_frac;

            for wi in 0..w_count {
                let w_frac = (wi as f64) / ((w_count - 1) as f64);
                let w = w_min + (w_max - w_min) * w_frac;

                let mut x = pose.x.as_f64();
                let mut y = pose.y.as_f64();
                let mut theta = pose.theta.as_f64();
                let mut min_clearance = search_r.as_f64();
                let mut collision = false;

                for _ in 0..steps {
                    x += v * libm::cos(theta) * sim_dt;
                    y += v * libm::sin(theta) * sim_dt;
                    theta = normalize_angle(Radians::new(theta + w * sim_dt)).as_f64();

                    let pt = Vec2::new(x, y);
                    if grid.is_world_occupied(pt) {
                        collision = true;
                        break;
                    }
                    let d = grid.nearest_obstacle_distance(pt, search_r).as_f64();
                    if d <= c.robot_radius.as_f64() {
                        collision = true;
                        break;
                    }
                    if d < min_clearance {
                        min_clearance = d;
                    }
                }

                if collision {
                    continue;
                }

                let target_angle = libm::atan2(goal.y - y, goal.x - x);
                let heading_err =
                    libm::fabs(normalize_angle(Radians::new(target_angle - theta)).as_f64());
                let heading_score = (core::f64::consts::PI - heading_err) / core::f64::consts::PI;
                let end_dist = Vec2::new(x, y).distance_to(goal);
                let progress_norm =
                    0.5 * (((start_dist - end_dist) / max_reach).clamp(-1.0, 1.0) + 1.0);
                let goal_score = 0.5 * heading_score + 0.5 * progress_norm;
                let clearance_score = (min_clearance / safe_margin.max(1e-6)).min(1.0);
                let vel_score = v / c.max_linear_vel.as_f64().max(1e-6);

                let score = c.heading_weight * goal_score
                    + c.clearance_weight * clearance_score
                    + c.velocity_weight * vel_score;

                if score > best_score {
                    best_score = score;
                    best_twist = Twist::new(
                        MetersPerSecond::new(v),
                        MetersPerSecond::new(0.0),
                        RadiansPerSecond::new(w),
                    );
                }
            }
        }

        best_twist
    }
}

trait SubLimit {
    fn sub_limit(self, delta: f64) -> f64;
}

impl SubLimit for f64 {
    #[inline]
    fn sub_limit(self, delta: f64) -> f64 {
        self - delta
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn dwa_accelerates_forward_toward_open_goal() {
        let grid = OccupancyGrid::new(20, 20, Meters::new(0.5), Vec2::new(-5.0, -5.0));
        let planner = DwaPlanner::new(DwaConfig::default());
        let cmd = planner.compute_command(
            Pose2D::new(Meters::new(0.0), Meters::new(0.0), Radians::new(0.0)),
            Twist::ZERO,
            Vec2::new(4.0, 0.0),
            &grid,
            Seconds::new(0.1),
        );
        // Must respect max_linear_accel * control_dt = 1.5 * 0.1 = 0.15 m/s.
        assert!(cmd.linear_x.as_f64() > 0.05);
        assert!(cmd.linear_x.as_f64() <= 0.15 + 1e-9);
        assert!(cmd.angular_z.as_f64().abs() < 0.3);
    }

    #[test]
    fn dwa_steers_around_obstacle_ahead() {
        let mut grid = OccupancyGrid::new(20, 20, Meters::new(0.5), Vec2::new(-5.0, -5.0));
        // Obstacle directly ahead at x in [0.5, 1.0], y in [-0.5, 0.5].
        grid.mark_obstacle_rect(11, 9, 11, 10);

        let planner = DwaPlanner::new(DwaConfig::default());
        let cmd = planner.compute_command(
            Pose2D::new(Meters::new(0.0), Meters::new(0.62), Radians::new(0.0)),
            Twist::new(
                MetersPerSecond::new(0.5),
                MetersPerSecond::new(0.0),
                RadiansPerSecond::new(0.0),
            ),
            Vec2::new(4.0, 0.62),
            &grid,
            Seconds::new(0.2),
        );
        assert!(
            cmd.angular_z.as_f64() > 0.05,
            "expected left turn away from obstacle, got {:?}",
            cmd
        );
    }

    #[test]
    fn dwa_closed_loop_navigates_around_obstacle_without_collision() {
        let mut grid = OccupancyGrid::new(24, 24, Meters::new(0.5), Vec2::new(-6.0, -6.0));
        // Obstacle spanning x in [1.0, 1.5], y in [-0.5, 0.5]
        grid.mark_obstacle_rect(14, 11, 14, 12);

        let cfg = DwaConfig::default();
        let planner = DwaPlanner::new(cfg);
        let inflated = grid.inflated(cfg.robot_radius);
        let start = Vec2::new(0.0, 0.15);
        let goal = Vec2::new(3.5, 0.0);
        let path = crate::astar::AStarPlanner::new()
            .plan(&inflated, start, goal, None)
            .expect("global A* path");

        let dt = 0.1_f64;
        let mut pose = Pose2D::new(
            Meters::new(start.x),
            Meters::new(start.y),
            Radians::new(0.0),
        );
        let mut twist = Twist::ZERO;
        let mut wp_idx = 0usize;

        for _ in 0..150 {
            let pos = Vec2::new(pose.x.as_f64(), pose.y.as_f64());
            let clearance = grid
                .nearest_obstacle_distance(pos, Meters::new(2.0))
                .as_f64();
            assert!(
                clearance > cfg.robot_radius.as_f64() * 0.5,
                "collision risk at {pos:?}: clearance={clearance}"
            );
            if pos.distance_to(goal) < 0.6 {
                return;
            }
            while wp_idx + 1 < path.len() && pos.distance_to(path[wp_idx]) < 0.75 {
                wp_idx += 1;
            }
            let target = path.get(wp_idx).copied().unwrap_or(goal);
            twist = planner.compute_command(pose, twist, target, &grid, Seconds::new(dt));
            let v = twist.linear_x.as_f64();
            let w = twist.angular_z.as_f64();
            let th = pose.theta.as_f64();
            pose.x = Meters::new(pose.x.as_f64() + v * libm::cos(th) * dt);
            pose.y = Meters::new(pose.y.as_f64() + v * libm::sin(th) * dt);
            pose.theta = normalize_angle(Radians::new(th + w * dt));
        }

        let final_pos = Vec2::new(pose.x.as_f64(), pose.y.as_f64());
        assert!(
            final_pos.distance_to(goal) < 0.6,
            "robot failed to reach goal; final_pos={final_pos:?}"
        );
    }
}
