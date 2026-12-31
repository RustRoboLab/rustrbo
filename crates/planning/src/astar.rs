//! 8-connected A* global path planner with optional stair-step feasibility checks.

use std::cmp::Ordering;
use std::collections::BinaryHeap;

use crate::grid::{GridCoord, OccupancyGrid, StepFeasibilityConfig, TerrainTransition};
use rustrbo_core::geometry::Vec2;
use serde::{Deserialize, Serialize};

/// Errors produced by global path planning.
#[derive(Copy, Clone, Debug, Eq, PartialEq, Hash, Serialize, Deserialize)]
pub enum PlanningError {
    OutOfBounds,
    StartOccupied,
    GoalOccupied,
    NoPathFound,
}

#[derive(Copy, Clone, Debug)]
struct OpenNode {
    f_score: f64,
    coord: GridCoord,
}

impl PartialEq for OpenNode {
    fn eq(&self, other: &Self) -> bool {
        self.f_score.to_bits() == other.f_score.to_bits() && self.coord == other.coord
    }
}

impl Eq for OpenNode {}

impl Ord for OpenNode {
    fn cmp(&self, other: &Self) -> Ordering {
        // Reverse ordering so BinaryHeap behaves as a min-heap.
        other
            .f_score
            .total_cmp(&self.f_score)
            .then_with(|| self.coord.x.cmp(&other.coord.x))
            .then_with(|| self.coord.y.cmp(&other.coord.y))
    }
}

impl PartialOrd for OpenNode {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

/// 8-connected A* planner operating over `OccupancyGrid`.
#[derive(Copy, Clone, Debug, Default, Serialize, Deserialize)]
pub struct AStarPlanner;

impl AStarPlanner {
    pub const fn new() -> Self {
        Self
    }

    /// Computes a collision-free world-space waypoint path from `start` to `goal`.
    pub fn plan(
        &self,
        grid: &OccupancyGrid,
        start: Vec2,
        goal: Vec2,
        step_cfg: Option<&StepFeasibilityConfig>,
    ) -> Result<Vec<Vec2>, PlanningError> {
        let start_c = grid
            .world_to_grid(start)
            .ok_or(PlanningError::OutOfBounds)?;
        let goal_c = grid.world_to_grid(goal).ok_or(PlanningError::OutOfBounds)?;

        if grid.is_occupied(start_c) {
            return Err(PlanningError::StartOccupied);
        }
        if grid.is_occupied(goal_c) {
            return Err(PlanningError::GoalOccupied);
        }
        if start_c == goal_c {
            return Ok(vec![goal]);
        }

        let w = grid.width();
        let h = grid.height();
        let total = w.saturating_mul(h);

        let mut g_scores = vec![f64::INFINITY; total];
        let mut came_from: Vec<Option<GridCoord>> = vec![None; total];
        let mut open = BinaryHeap::new();

        let idx_of = |c: GridCoord| c.y.saturating_mul(w).saturating_add(c.x);
        if let Some(slot) = g_scores.get_mut(idx_of(start_c)) {
            *slot = 0.0;
        }
        open.push(OpenNode {
            f_score: octile_heuristic(start_c, goal_c),
            coord: start_c,
        });

        const DIRS: [(isize, isize, f64); 8] = [
            (1, 0, 1.0),
            (-1, 0, 1.0),
            (0, 1, 1.0),
            (0, -1, 1.0),
            (1, 1, core::f64::consts::SQRT_2),
            (1, -1, core::f64::consts::SQRT_2),
            (-1, 1, core::f64::consts::SQRT_2),
            (-1, -1, core::f64::consts::SQRT_2),
        ];

        while let Some(current) = open.pop() {
            if current.coord == goal_c {
                return Ok(reconstruct_path(grid, &came_from, goal_c));
            }

            let cur_idx = idx_of(current.coord);
            let cur_g = g_scores.get(cur_idx).copied().unwrap_or(f64::INFINITY);
            if current.f_score > cur_g + octile_heuristic(current.coord, goal_c) + 1e-9 {
                continue;
            }

            for (dx, dy, base_cost) in DIRS {
                let nx = (current.coord.x as isize) + dx;
                let ny = (current.coord.y as isize) + dy;
                if nx < 0 || ny < 0 {
                    continue;
                }
                let next = GridCoord::new(nx as usize, ny as usize);
                if !grid.in_bounds(next) || grid.is_occupied(next) {
                    continue;
                }

                // Prevent diagonal corner cutting through adjacent occupied cells.
                if dx != 0 && dy != 0 {
                    let side_a = GridCoord::new(next.x, current.coord.y);
                    let side_b = GridCoord::new(current.coord.x, next.y);
                    if grid.is_occupied(side_a) || grid.is_occupied(side_b) {
                        continue;
                    }
                }

                let terrain_mult = match step_cfg {
                    Some(cfg) => match grid.check_step_feasibility(current.coord, next, cfg) {
                        TerrainTransition::Flat => 1.0,
                        TerrainTransition::ClimbableStair(_)
                        | TerrainTransition::DescendableStair(_) => cfg.stair_cost_multiplier,
                        TerrainTransition::Blocked => continue,
                    },
                    None => 1.0,
                };

                let tentative_g = cur_g + base_cost * terrain_mult;
                let next_idx = idx_of(next);
                let prev_best = g_scores.get(next_idx).copied().unwrap_or(f64::INFINITY);
                if tentative_g < prev_best {
                    if let Some(slot) = g_scores.get_mut(next_idx) {
                        *slot = tentative_g;
                    }
                    if let Some(parent) = came_from.get_mut(next_idx) {
                        *parent = Some(current.coord);
                    }
                    open.push(OpenNode {
                        f_score: tentative_g + octile_heuristic(next, goal_c),
                        coord: next,
                    });
                }
            }
        }

        Err(PlanningError::NoPathFound)
    }
}

fn octile_heuristic(a: GridCoord, b: GridCoord) -> f64 {
    let dx = a.x.abs_diff(b.x) as f64;
    let dy = a.y.abs_diff(b.y) as f64;
    let diag = dx.min(dy);
    let straight = dx.max(dy) - diag;
    straight + core::f64::consts::SQRT_2 * diag
}

fn reconstruct_path(
    grid: &OccupancyGrid,
    came_from: &[Option<GridCoord>],
    goal: GridCoord,
) -> Vec<Vec2> {
    let w = grid.width();
    let mut coords = Vec::new();
    let mut current = Some(goal);
    while let Some(c) = current {
        coords.push(c);
        let idx = c.y.saturating_mul(w).saturating_add(c.x);
        current = came_from.get(idx).and_then(|p| *p);
    }
    coords.reverse();
    coords
        .into_iter()
        .filter_map(|c| grid.grid_to_world(c))
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use rustrbo_core::units::Meters;

    #[test]
    fn astar_routes_around_wall() {
        let mut grid = OccupancyGrid::new(10, 10, Meters::new(1.0), Vec2::new(0.0, 0.0));
        // Vertical wall leaving a gap at y = 8.
        grid.mark_obstacle_rect(5, 0, 5, 7);

        let planner = AStarPlanner::new();
        let path = planner
            .plan(&grid, Vec2::new(1.5, 2.5), Vec2::new(8.5, 2.5), None)
            .expect("path exists");
        assert!(path.len() > 8);
        for pt in &path {
            assert!(!grid.is_world_occupied(*pt));
        }
        // Must have navigated around the wall via y >= 8.
        assert!(path.iter().any(|p| p.y >= 8.0));
    }

    #[test]
    fn astar_respects_stair_feasibility_for_quadruped_vs_wheeled() {
        let mut grid = OccupancyGrid::new(5, 3, Meters::new(1.0), Vec2::new(0.0, 0.0));
        // Step barrier spanning full height at x = 2 (0.16 m rise).
        for y in 0..3 {
            grid.set_elevation(GridCoord::new(2, y), Meters::new(0.16));
            grid.set_elevation(GridCoord::new(3, y), Meters::new(0.16));
            grid.set_elevation(GridCoord::new(4, y), Meters::new(0.16));
        }

        let planner = AStarPlanner::new();
        let quad = StepFeasibilityConfig::quadruped_default();
        let wheeled = StepFeasibilityConfig::wheeled_default();

        assert!(
            planner
                .plan(&grid, Vec2::new(0.5, 1.5), Vec2::new(4.5, 1.5), Some(&quad))
                .is_ok()
        );
        assert_eq!(
            planner.plan(
                &grid,
                Vec2::new(0.5, 1.5),
                Vec2::new(4.5, 1.5),
                Some(&wheeled)
            ),
            Err(PlanningError::NoPathFound)
        );
    }
}
