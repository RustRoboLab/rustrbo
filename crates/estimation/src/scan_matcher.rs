//! `#![no_std]` 2D correlative scan-to-map matcher refining `Pose2D` against an occupancy grid.

use rustrbo_core::geometry::{Pose2D, Vec2, normalize_angle};
use rustrbo_core::sensors::LaserScan;
use rustrbo_core::units::{Meters, Radians};
use serde::{Deserialize, Serialize};

/// Borrowed compact occupancy map view (`0 = free`, `1 = occupied`, `2 = unknown`).
#[derive(Copy, Clone, Debug)]
pub struct OccupancyMapView<'a> {
    pub width: usize,
    pub height: usize,
    pub resolution: Meters,
    pub origin: Vec2,
    pub cells: &'a [u8],
}

impl<'a> OccupancyMapView<'a> {
    /// Returns `true` if world point `(x, y)` maps inside an occupied cell.
    #[inline]
    pub fn is_occupied_world(&self, x: f64, y: f64) -> bool {
        let res = self.resolution.as_f64();
        if res <= 0.0 || !x.is_finite() || !y.is_finite() {
            return false;
        }
        let gx = libm::floor((x - self.origin.x) / res) as isize;
        let gy = libm::floor((y - self.origin.y) / res) as isize;
        self.is_occupied_grid(gx, gy)
    }

    #[inline]
    pub fn is_occupied_grid(&self, gx: isize, gy: isize) -> bool {
        if gx < 0 || gy < 0 {
            return false;
        }
        let ux = gx as usize;
        let uy = gy as usize;
        if ux >= self.width || uy >= self.height {
            return false;
        }
        let idx = uy.saturating_mul(self.width).saturating_add(ux);
        self.cells.get(idx).copied() == Some(1)
    }

    /// Smooth hit likelihood kernel: `1.0` for direct occupied cell, `0.4` for 4-neighbor.
    pub fn hit_score(&self, x: f64, y: f64) -> f64 {
        let res = self.resolution.as_f64();
        if res <= 0.0 || !x.is_finite() || !y.is_finite() {
            return 0.0;
        }
        let gx = libm::floor((x - self.origin.x) / res) as isize;
        let gy = libm::floor((y - self.origin.y) / res) as isize;
        if self.is_occupied_grid(gx, gy) {
            return 1.0;
        }
        if self.is_occupied_grid(gx + 1, gy)
            || self.is_occupied_grid(gx - 1, gy)
            || self.is_occupied_grid(gx, gy + 1)
            || self.is_occupied_grid(gx, gy - 1)
        {
            return 0.4;
        }
        0.0
    }
}

/// Search window bounds and step sizes for correlative scan matching.
#[derive(Copy, Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ScanMatchConfig {
    pub search_radius_xy: Meters,
    pub xy_step: Meters,
    pub search_radius_yaw: Radians,
    pub yaw_step: Radians,
    pub max_rays_used: usize,
    pub min_score_ratio: f64,
}

impl Default for ScanMatchConfig {
    fn default() -> Self {
        Self {
            search_radius_xy: Meters::new(0.30),
            xy_step: Meters::new(0.05),
            search_radius_yaw: Radians::new(0.20),
            yaw_step: Radians::new(0.025),
            max_rays_used: 72,
            min_score_ratio: 0.15,
        }
    }
}

/// Refined pose and normalized alignment confidence returned by `ScanMatcher`.
#[derive(Copy, Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ScanMatchResult {
    pub pose: Pose2D,
    pub score: f64,
    pub rays_evaluated: usize,
}

/// Zero-allocation 2D correlative scan-to-map matcher.
#[derive(Copy, Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ScanMatcher {
    config: ScanMatchConfig,
}

impl ScanMatcher {
    pub const fn new(config: ScanMatchConfig) -> Self {
        Self { config }
    }

    /// Searches around `initial_pose` to maximize scan endpoint correlation against `map`.
    ///
    /// Returns `None` if no valid rays are available or best normalized score is below threshold.
    pub fn match_scan(
        &self,
        initial_pose: Pose2D,
        scan: &LaserScan,
        map: &OccupancyMapView<'_>,
    ) -> Option<ScanMatchResult> {
        let c = &self.config;
        let xy_step = c.xy_step.as_f64();
        let yaw_step = c.yaw_step.as_f64();
        if xy_step <= 0.0 || yaw_step <= 0.0 || scan.is_empty() {
            return None;
        }

        let ranges = scan.ranges();
        let stride = (ranges.len() / c.max_rays_used.max(1)).max(1);
        let min_r = scan.range_min.as_f64();
        let max_r = scan.range_max.as_f64();

        let n_xy = libm::floor(c.search_radius_xy.as_f64().max(0.0) / xy_step) as isize;
        let n_yaw = libm::floor(c.search_radius_yaw.as_f64().max(0.0) / yaw_step) as isize;

        let mut best_score = -1.0_f64;
        let mut best_penalty = f64::INFINITY;
        let mut best_pose = initial_pose;
        let mut best_rays = 0usize;

        for iy in -n_yaw..=n_yaw {
            let dtheta = (iy as f64) * yaw_step;
            let cand_theta = normalize_angle(Radians::new(initial_pose.theta.as_f64() + dtheta));
            let th = cand_theta.as_f64();

            for oy in -n_xy..=n_xy {
                let dy = (oy as f64) * xy_step;
                let cand_y = initial_pose.y.as_f64() + dy;

                for ox in -n_xy..=n_xy {
                    let dx = (ox as f64) * xy_step;
                    let cand_x = initial_pose.x.as_f64() + dx;

                    let mut score_sum = 0.0;
                    let mut count = 0usize;

                    for (i, &r_f32) in ranges.iter().enumerate().step_by(stride) {
                        let r = f64::from(r_f32);
                        if !r.is_finite() || r < min_r || r >= max_r - 1e-3 {
                            continue;
                        }
                        let Some(local_a) = scan.angle_at(i) else {
                            continue;
                        };
                        let ang = th + local_a.as_f64();
                        let ex = cand_x + r * libm::cos(ang);
                        let ey = cand_y + r * libm::sin(ang);
                        score_sum += map.hit_score(ex, ey);
                        count += 1;
                    }

                    if count == 0 {
                        continue;
                    }
                    let norm_score = score_sum / (count as f64);
                    // Small tie-breaker preferring smaller pose deviation.
                    let penalty = dx * dx + dy * dy + 0.1 * dtheta * dtheta;
                    if norm_score > best_score + 1e-9
                        || ((norm_score - best_score).abs() <= 1e-9 && penalty < best_penalty)
                    {
                        best_score = norm_score;
                        best_penalty = penalty;
                        best_pose =
                            Pose2D::new(Meters::new(cand_x), Meters::new(cand_y), cand_theta);
                        best_rays = count;
                    }
                }
            }
        }

        if best_rays == 0 || best_score < c.min_score_ratio {
            return None;
        }

        Some(ScanMatchResult {
            pose: best_pose,
            score: best_score,
            rays_evaluated: best_rays,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use core::f64::consts::PI;
    use rustrbo_core::units::TimestampNs;

    #[test]
    fn scan_matcher_recovers_over_80_percent_of_pose_drift() {
        // 40×40 grid, 0.10 m resolution -> 4.0 m × 4.0 m room with perimeter walls.
        let w = 40usize;
        let h = 40usize;
        let res = 0.10_f64;
        let mut cells = [0u8; 40 * 40];
        for y in 0..h {
            for x in 0..w {
                if x == 0 || x == w - 1 || y == 0 || y == h - 1 || (x == 25 && y < 22) {
                    cells[y * w + x] = 1;
                }
            }
        }
        let map = OccupancyMapView {
            width: w,
            height: h,
            resolution: Meters::new(res),
            origin: Vec2::new(0.0, 0.0),
            cells: &cells,
        };

        // Ground-truth pose inside the room.
        let truth = Pose2D::new(Meters::new(1.25), Meters::new(1.55), Radians::new(0.20));

        // Raycast synthetic 72-ray scan against the occupied map from `truth`.
        let rays = 72usize;
        let angle_inc = 2.0 * PI / (rays as f64);
        let mut scan = LaserScan::new(
            TimestampNs::from_millis(100),
            Radians::new(-PI),
            Radians::new(angle_inc),
            Meters::new(0.1),
            Meters::new(6.0),
        );
        for i in 0..rays {
            let world_a = truth.theta.as_f64() - PI + angle_inc * (i as f64);
            let dx = libm::cos(world_a);
            let dy = libm::sin(world_a);
            let mut r = 0.1_f64;
            let mut hit = 6.0_f64;
            while r < 6.0 {
                let px = truth.x.as_f64() + r * dx;
                let py = truth.y.as_f64() + r * dy;
                if map.is_occupied_world(px, py) {
                    hit = r;
                    break;
                }
                r += 0.02;
            }
            assert!(scan.push_range(hit as f32));
        }

        // Introduce significant odometry drift.
        let drifted = Pose2D::new(
            Meters::new(truth.x.as_f64() + 0.20),
            Meters::new(truth.y.as_f64() - 0.15),
            Radians::new(truth.theta.as_f64() + 0.12),
        );
        let initial_err = drifted.distance_to(truth).as_f64();

        let matcher = ScanMatcher::new(ScanMatchConfig::default());
        let matched = matcher
            .match_scan(drifted, &scan, &map)
            .expect("scan match should succeed");
        let final_err = matched.pose.distance_to(truth).as_f64();
        let yaw_err = normalize_angle(Radians::new(
            matched.pose.theta.as_f64() - truth.theta.as_f64(),
        ))
        .as_f64()
        .abs();

        assert!(
            final_err <= initial_err * 0.20,
            "expected >=80% drift recovery: initial={initial_err:.4}m final={final_err:.4}m"
        );
        assert!(
            yaw_err <= 0.03,
            "expected yaw err <= 0.03 rad, got {yaw_err:.4}"
        );
        assert!(matched.score > 0.85, "score={}", matched.score);
    }
}
