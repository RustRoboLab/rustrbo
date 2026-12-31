//! 2D occupancy grid with optional elevation layer and stair-step feasibility checks.

use rustrbo_core::geometry::Vec2;
use rustrbo_core::units::Meters;
use serde::{Deserialize, Serialize};

/// Discrete cell coordinate inside an `OccupancyGrid`.
#[derive(Copy, Clone, Debug, Eq, PartialEq, Hash, Serialize, Deserialize)]
pub struct GridCoord {
    pub x: usize,
    pub y: usize,
}

impl GridCoord {
    #[inline]
    pub const fn new(x: usize, y: usize) -> Self {
        Self { x, y }
    }
}

/// Occupancy classification for a grid cell.
#[derive(Copy, Clone, Debug, Default, Eq, PartialEq, Hash, Serialize, Deserialize)]
pub enum CellState {
    #[default]
    Free,
    Occupied,
    Unknown,
}

/// Step-height limits governing stair climbing vs blocked cliffs.
#[derive(Copy, Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct StepFeasibilityConfig {
    /// Maximum vertical rise a robot can climb in one step (e.g., `0.19 m` for quadruped, `0.03 m` for wheeled).
    pub max_step_height: Meters,
    /// Maximum vertical drop allowed without blocking.
    pub max_drop_height: Meters,
    /// Minimum vertical rise classified as a stair step rather than flat terrain.
    pub min_stair_rise: Meters,
    /// Extra path cost multiplier applied to stair cells.
    pub stair_cost_multiplier: f64,
}

impl StepFeasibilityConfig {
    pub const fn quadruped_default() -> Self {
        Self {
            max_step_height: Meters::new(0.19),
            max_drop_height: Meters::new(0.22),
            min_stair_rise: Meters::new(0.05),
            stair_cost_multiplier: 1.8,
        }
    }

    pub const fn wheeled_default() -> Self {
        Self {
            max_step_height: Meters::new(0.03),
            max_drop_height: Meters::new(0.04),
            min_stair_rise: Meters::new(0.02),
            stair_cost_multiplier: 3.0,
        }
    }
}

/// Traversability classification between two adjacent grid cells.
#[derive(Copy, Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum TerrainTransition {
    Flat,
    ClimbableStair(Meters),
    DescendableStair(Meters),
    Blocked,
}

/// 2D occupancy grid with an aligned elevation map (in meters).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct OccupancyGrid {
    width: usize,
    height: usize,
    resolution: Meters,
    origin: Vec2,
    cells: Vec<CellState>,
    elevation: Vec<f32>,
}

impl OccupancyGrid {
    /// Allocates a new free, flat occupancy grid.
    pub fn new(width: usize, height: usize, resolution: Meters, origin: Vec2) -> Self {
        let len = width.saturating_mul(height);
        Self {
            width,
            height,
            resolution,
            origin,
            cells: vec![CellState::Free; len],
            elevation: vec![0.0; len],
        }
    }

    #[inline]
    pub const fn width(&self) -> usize {
        self.width
    }

    #[inline]
    pub const fn height(&self) -> usize {
        self.height
    }

    #[inline]
    pub const fn resolution(&self) -> Meters {
        self.resolution
    }

    #[inline]
    pub const fn origin(&self) -> Vec2 {
        self.origin
    }

    #[inline]
    pub fn in_bounds(&self, coord: GridCoord) -> bool {
        coord.x < self.width && coord.y < self.height
    }

    #[inline]
    fn index(&self, coord: GridCoord) -> Option<usize> {
        if self.in_bounds(coord) {
            Some(coord.y.saturating_mul(self.width).saturating_add(coord.x))
        } else {
            None
        }
    }

    /// Converts a world-frame 2D point into grid coordinates, if inside bounds.
    pub fn world_to_grid(&self, p: Vec2) -> Option<GridCoord> {
        let res = self.resolution.as_f64();
        if !res.is_finite() || res <= 0.0 || !p.x.is_finite() || !p.y.is_finite() {
            return None;
        }
        let gx = libm::floor((p.x - self.origin.x) / res);
        let gy = libm::floor((p.y - self.origin.y) / res);
        if gx < 0.0 || gy < 0.0 {
            return None;
        }
        let coord = GridCoord::new(gx as usize, gy as usize);
        if self.in_bounds(coord) {
            Some(coord)
        } else {
            None
        }
    }

    /// Converts grid coordinates to the center of that cell in world coordinates.
    pub fn grid_to_world(&self, coord: GridCoord) -> Option<Vec2> {
        if !self.in_bounds(coord) {
            return None;
        }
        let res = self.resolution.as_f64();
        Some(Vec2::new(
            self.origin.x + (coord.x as f64 + 0.5) * res,
            self.origin.y + (coord.y as f64 + 0.5) * res,
        ))
    }

    pub fn cell(&self, coord: GridCoord) -> Option<CellState> {
        let idx = self.index(coord)?;
        self.cells.get(idx).copied()
    }

    pub fn set_cell(&mut self, coord: GridCoord, state: CellState) -> bool {
        let Some(idx) = self.index(coord) else {
            return false;
        };
        if let Some(slot) = self.cells.get_mut(idx) {
            *slot = state;
            true
        } else {
            false
        }
    }

    #[inline]
    pub fn is_occupied(&self, coord: GridCoord) -> bool {
        matches!(self.cell(coord), Some(CellState::Occupied))
    }

    pub fn is_world_occupied(&self, p: Vec2) -> bool {
        match self.world_to_grid(p) {
            Some(c) => self.is_occupied(c),
            None => true,
        }
    }

    pub fn set_elevation(&mut self, coord: GridCoord, height: Meters) -> bool {
        let Some(idx) = self.index(coord) else {
            return false;
        };
        if let Some(slot) = self.elevation.get_mut(idx) {
            *slot = height.as_f64() as f32;
            true
        } else {
            false
        }
    }

    pub fn elevation_at(&self, coord: GridCoord) -> Option<Meters> {
        let idx = self.index(coord)?;
        self.elevation.get(idx).map(|&h| Meters::new(f64::from(h)))
    }

    /// Marks an axis-aligned rectangular region in grid coordinates as occupied.
    pub fn mark_obstacle_rect(&mut self, x0: usize, y0: usize, x1: usize, y1: usize) {
        for y in y0..=y1.min(self.height.saturating_sub(1)) {
            for x in x0..=x1.min(self.width.saturating_sub(1)) {
                let _ = self.set_cell(GridCoord::new(x, y), CellState::Occupied);
            }
        }
    }

    /// Evaluates whether stepping from `from` to `to` is flat, a climbable/descendable stair, or blocked.
    pub fn check_step_feasibility(
        &self,
        from: GridCoord,
        to: GridCoord,
        cfg: &StepFeasibilityConfig,
    ) -> TerrainTransition {
        if !self.in_bounds(from) || !self.in_bounds(to) || self.is_occupied(to) {
            return TerrainTransition::Blocked;
        }
        let (Some(h_from), Some(h_to)) = (self.elevation_at(from), self.elevation_at(to)) else {
            return TerrainTransition::Blocked;
        };
        let delta = h_to.as_f64() - h_from.as_f64();
        let min_rise = cfg.min_stair_rise.as_f64();
        if delta > cfg.max_step_height.as_f64() || delta < -cfg.max_drop_height.as_f64() {
            TerrainTransition::Blocked
        } else if delta >= min_rise {
            TerrainTransition::ClimbableStair(Meters::new(delta))
        } else if delta <= -min_rise {
            TerrainTransition::DescendableStair(Meters::new(-delta))
        } else {
            TerrainTransition::Flat
        }
    }

    /// Returns the shortest Euclidean distance from world point `p` to the surface of any
    /// occupied cell within `search_radius` (`0.0` inside or on an occupied cell boundary).
    pub fn nearest_obstacle_distance(&self, p: Vec2, search_radius: Meters) -> Meters {
        let res = self.resolution.as_f64();
        if res <= 0.0 || !p.x.is_finite() || !p.y.is_finite() {
            return Meters::new(0.0);
        }
        let half = 0.5 * res;
        let r_m = search_radius.as_f64().max(0.0);
        let r_cells = libm::ceil(r_m / res) as isize + 1;
        let center_x = libm::floor((p.x - self.origin.x) / res) as isize;
        let center_y = libm::floor((p.y - self.origin.y) / res) as isize;

        let mut best = r_m;
        for dy in -r_cells..=r_cells {
            for dx in -r_cells..=r_cells {
                let cx = center_x + dx;
                let cy = center_y + dy;
                if cx < 0 || cy < 0 {
                    continue;
                }
                let coord = GridCoord::new(cx as usize, cy as usize);
                if self.is_occupied(coord)
                    && let Some(cell_center) = self.grid_to_world(coord)
                {
                    let qx = (libm::fabs(p.x - cell_center.x) - half).max(0.0);
                    let qy = (libm::fabs(p.y - cell_center.y) - half).max(0.0);
                    let d = libm::hypot(qx, qy);
                    if d < best {
                        best = d;
                    }
                }
            }
        }
        Meters::new(best)
    }

    /// Returns a copy of the grid with occupied cells inflated by `radius`.
    pub fn inflated(&self, radius: Meters) -> Self {
        let res = self.resolution.as_f64();
        if res <= 0.0 || radius.as_f64() <= 0.0 {
            return self.clone();
        }
        let half = 0.5 * res;
        let r_cells = libm::ceil((radius.as_f64() + half) / res) as isize;
        let r_sq = radius.as_f64() * radius.as_f64();
        let mut out = self.clone();

        for y in 0..self.height {
            for x in 0..self.width {
                if !self.is_occupied(GridCoord::new(x, y)) {
                    continue;
                }
                for dy in -r_cells..=r_cells {
                    for dx in -r_cells..=r_cells {
                        let qx = ((dx.unsigned_abs() as f64) * res - half).max(0.0);
                        let qy = ((dy.unsigned_abs() as f64) * res - half).max(0.0);
                        if qx * qx + qy * qy > r_sq {
                            continue;
                        }
                        let nx = (x as isize) + dx;
                        let ny = (y as isize) + dy;
                        if nx >= 0 && ny >= 0 {
                            let _ = out.set_cell(
                                GridCoord::new(nx as usize, ny as usize),
                                CellState::Occupied,
                            );
                        }
                    }
                }
            }
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn world_grid_roundtrip_and_bounds() {
        let grid = OccupancyGrid::new(10, 10, Meters::new(0.5), Vec2::new(-1.0, -1.0));
        let c = grid
            .world_to_grid(Vec2::new(0.25, 0.75))
            .expect("in bounds");
        assert_eq!(c, GridCoord::new(2, 3));
        let w = grid.grid_to_world(c).expect("world");
        assert!((w.x - 0.25).abs() < 1e-9);
        assert!((w.y - 0.75).abs() < 1e-9);
        assert_eq!(grid.world_to_grid(Vec2::new(-5.0, 0.0)), None);
    }

    #[test]
    fn stair_step_feasibility_distinguishes_quadruped_and_wheeled() {
        let mut grid = OccupancyGrid::new(4, 1, Meters::new(0.3), Vec2::new(0.0, 0.0));
        grid.set_elevation(GridCoord::new(0, 0), Meters::new(0.0));
        grid.set_elevation(GridCoord::new(1, 0), Meters::new(0.16)); // typical stair step
        grid.set_elevation(GridCoord::new(2, 0), Meters::new(0.45)); // steep wall/ledge

        let quad = StepFeasibilityConfig::quadruped_default();
        let wheeled = StepFeasibilityConfig::wheeled_default();

        assert!(matches!(
            grid.check_step_feasibility(GridCoord::new(0, 0), GridCoord::new(1, 0), &quad),
            TerrainTransition::ClimbableStair(h) if (h.as_f64() - 0.16).abs() < 1e-5
        ));
        assert_eq!(
            grid.check_step_feasibility(GridCoord::new(0, 0), GridCoord::new(1, 0), &wheeled),
            TerrainTransition::Blocked
        );
        assert_eq!(
            grid.check_step_feasibility(GridCoord::new(1, 0), GridCoord::new(2, 0), &quad),
            TerrainTransition::Blocked
        );
        assert!(matches!(
            grid.check_step_feasibility(GridCoord::new(1, 0), GridCoord::new(0, 0), &quad),
            TerrainTransition::DescendableStair(_)
        ));
    }

    #[test]
    fn inflated_grid_expands_orthogonal_neighbors_by_surface_distance() {
        let mut grid = OccupancyGrid::new(5, 5, Meters::new(0.5), Vec2::new(0.0, 0.0));
        grid.set_cell(GridCoord::new(2, 2), CellState::Occupied);
        let inf = grid.inflated(Meters::new(0.25));
        assert!(inf.is_occupied(GridCoord::new(2, 2)));
        assert!(inf.is_occupied(GridCoord::new(3, 2)));
        assert!(inf.is_occupied(GridCoord::new(1, 2)));
        assert!(inf.is_occupied(GridCoord::new(2, 3)));
        assert!(inf.is_occupied(GridCoord::new(2, 1)));
    }
}
