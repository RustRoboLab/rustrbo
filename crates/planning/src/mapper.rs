//! Log-odds Bayesian 2D occupancy grid mapper using integer Bresenham raytracing.

use crate::grid::{CellState, GridCoord, OccupancyGrid};
use rustrbo_core::geometry::{Pose2D, Vec2};
use rustrbo_core::sensors::LaserScan;
use rustrbo_core::units::Meters;
use serde::{Deserialize, Serialize};

/// Log-odds update parameters and classification thresholds for `OccupancyMapper`.
#[derive(Copy, Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct MapperConfig {
    pub l_occ: f32,
    pub l_free: f32,
    pub l_min: f32,
    pub l_max: f32,
    pub occ_threshold: f32,
    pub free_threshold: f32,
}

impl Default for MapperConfig {
    fn default() -> Self {
        Self {
            l_occ: 0.85,
            l_free: -0.40,
            l_min: -4.0,
            l_max: 4.0,
            occ_threshold: 0.70,
            free_threshold: -0.50,
        }
    }
}

/// Incremental 2D log-odds occupancy mapper updating an `OccupancyGrid` from `LaserScan`s.
#[derive(Clone, Debug)]
pub struct OccupancyMapper {
    config: MapperConfig,
    grid: OccupancyGrid,
    log_odds: Vec<f32>,
}

impl OccupancyMapper {
    /// Creates a mapper initialized with all cells marked `CellState::Unknown` (log-odds `0.0`).
    pub fn new(
        width: usize,
        height: usize,
        resolution: Meters,
        origin: Vec2,
        config: MapperConfig,
    ) -> Self {
        let mut grid = OccupancyGrid::new(width, height, resolution, origin);
        for y in 0..height {
            for x in 0..width {
                let _ = grid.set_cell(GridCoord::new(x, y), CellState::Unknown);
            }
        }
        let len = width.saturating_mul(height);
        Self {
            config,
            grid,
            log_odds: vec![0.0; len],
        }
    }

    #[inline]
    pub const fn grid(&self) -> &OccupancyGrid {
        &self.grid
    }

    /// Returns the current log-odds value at `coord`, if inside bounds.
    pub fn log_odds_at(&self, coord: GridCoord) -> Option<f32> {
        if !self.grid.in_bounds(coord) {
            return None;
        }
        let idx = coord
            .y
            .saturating_mul(self.grid.width())
            .saturating_add(coord.x);
        self.log_odds.get(idx).copied()
    }

    /// Exports a compact occupancy buffer (`0 = free`, `1 = occupied`, `2 = unknown`)
    /// compatible with `rustrbo-estimation`'s `#![no_std]` `ScanMatcher`.
    pub fn export_occupancy_bytes(&self) -> Vec<u8> {
        let w = self.grid.width();
        let h = self.grid.height();
        let mut out = Vec::with_capacity(w.saturating_mul(h));
        for y in 0..h {
            for x in 0..w {
                let code = match self.grid.cell(GridCoord::new(x, y)) {
                    Some(CellState::Free) => 0u8,
                    Some(CellState::Occupied) => 1u8,
                    _ => 2u8,
                };
                out.push(code);
            }
        }
        out
    }

    /// Integrates one 2D `LaserScan` observed from `pose` using Bresenham raytracing.
    pub fn update_scan(&mut self, pose: Pose2D, scan: &LaserScan) {
        let res = self.grid.resolution().as_f64();
        if !res.is_finite() || res <= 0.0 {
            return;
        }
        let origin = self.grid.origin();
        let ox = pose.x.as_f64();
        let oy = pose.y.as_f64();
        let yaw = pose.theta.as_f64();
        if !ox.is_finite() || !oy.is_finite() || !yaw.is_finite() {
            return;
        }

        let start_x = libm::floor((ox - origin.x) / res) as isize;
        let start_y = libm::floor((oy - origin.y) / res) as isize;
        let min_r = scan.range_min.as_f64();
        let max_r = scan.range_max.as_f64();

        for (i, &r_f32) in scan.ranges().iter().enumerate() {
            let r = f64::from(r_f32);
            if !r.is_finite() || r < min_r {
                continue;
            }
            let is_hit = r < max_r - 1e-3;
            let clipped_r = r.min(max_r);
            let Some(local_angle) = scan.angle_at(i) else {
                continue;
            };
            let world_angle = yaw + local_angle.as_f64();
            let ex = ox + clipped_r * libm::cos(world_angle);
            let ey = oy + clipped_r * libm::sin(world_angle);
            let end_x = libm::floor((ex - origin.x) / res) as isize;
            let end_y = libm::floor((ey - origin.y) / res) as isize;

            self.trace_ray(start_x, start_y, end_x, end_y, is_hit);
        }
    }

    fn trace_ray(&mut self, x0: isize, y0: isize, x1: isize, y1: isize, mark_hit: bool) {
        let mut x = x0;
        let mut y = y0;
        let dx = (x1 - x0).abs();
        let dy = -(y1 - y0).abs();
        let sx = if x0 < x1 { 1isize } else { -1isize };
        let sy = if y0 < y1 { 1isize } else { -1isize };
        let mut err = dx + dy;

        loop {
            let at_end = x == x1 && y == y1;
            if at_end {
                if mark_hit {
                    self.apply_log_odds(x, y, self.config.l_occ);
                } else {
                    self.apply_log_odds(x, y, self.config.l_free);
                }
                break;
            }

            self.apply_log_odds(x, y, self.config.l_free);

            let e2 = 2 * err;
            if e2 >= dy {
                err += dy;
                x += sx;
            }
            if e2 <= dx {
                err += dx;
                y += sy;
            }
        }
    }

    fn apply_log_odds(&mut self, gx: isize, gy: isize, delta: f32) {
        if gx < 0 || gy < 0 {
            return;
        }
        let coord = GridCoord::new(gx as usize, gy as usize);
        if !self.grid.in_bounds(coord) {
            return;
        }
        let idx = coord
            .y
            .saturating_mul(self.grid.width())
            .saturating_add(coord.x);
        let updated = match self.log_odds.get_mut(idx) {
            Some(slot) => {
                *slot = (*slot + delta).clamp(self.config.l_min, self.config.l_max);
                *slot
            }
            None => return,
        };

        let state = if updated >= self.config.occ_threshold {
            CellState::Occupied
        } else if updated <= self.config.free_threshold {
            CellState::Free
        } else {
            CellState::Unknown
        };
        let _ = self.grid.set_cell(coord, state);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use rustrbo_core::units::{Radians, TimestampNs};

    #[test]
    fn occupancy_mapper_converges_free_occupied_and_unknown_cells() {
        // 20×10 grid, 0.25 m resolution, origin at (0, 0) -> x in [0, 5], y in [0, 2.5].
        let mut mapper = OccupancyMapper::new(
            20,
            10,
            Meters::new(0.25),
            Vec2::new(0.0, 0.0),
            MapperConfig::default(),
        );
        let pose = Pose2D::new(Meters::new(0.6), Meters::new(1.25), Radians::new(0.0));

        // Ray straight ahead hits a wall at x = 2.6 m (grid x = 10, y = 5).
        let mut scan = LaserScan::new(
            TimestampNs::from_millis(10),
            Radians::new(0.0),
            Radians::new(0.05),
            Meters::new(0.1),
            Meters::new(5.0),
        );
        assert!(scan.push_range(2.0));

        // Before updates, wall cell is Unknown.
        assert_eq!(
            mapper.grid().cell(GridCoord::new(10, 5)),
            Some(CellState::Unknown)
        );

        for _ in 0..8 {
            mapper.update_scan(pose, &scan);
        }

        // Interior corridor cells converge to Free.
        assert_eq!(
            mapper.grid().cell(GridCoord::new(4, 5)),
            Some(CellState::Free)
        );
        assert_eq!(
            mapper.grid().cell(GridCoord::new(7, 5)),
            Some(CellState::Free)
        );
        // Hit cell converges to Occupied.
        assert_eq!(
            mapper.grid().cell(GridCoord::new(10, 5)),
            Some(CellState::Occupied)
        );
        // Behind-the-wall cell remains Unknown (occluded).
        assert_eq!(
            mapper.grid().cell(GridCoord::new(14, 5)),
            Some(CellState::Unknown)
        );

        let bytes = mapper.export_occupancy_bytes();
        assert_eq!(bytes[5 * 20 + 4], 0); // Free
        assert_eq!(bytes[5 * 20 + 10], 1); // Occupied
        assert_eq!(bytes[5 * 20 + 14], 2); // Unknown
    }
}
