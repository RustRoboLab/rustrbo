//! Global/local path planning, Bayesian 2D occupancy mapping, stair-step feasibility,
//! and Behavior Trees for **RustRbo**.
//!
//! Covers System 1 (`OccupancyGrid`, `OccupancyMapper`, `AStarPlanner`, `DwaPlanner`)
//! and System 2 (`BehaviorNode`, `Sequence`, `Selector`, `Condition`, `Action`).

#![cfg_attr(
    not(test),
    deny(clippy::unwrap_used, clippy::expect_used, clippy::panic)
)]

pub mod astar;
pub mod behavior_tree;
pub mod dwa;
pub mod grid;
pub mod mapper;

pub use astar::{AStarPlanner, PlanningError};
pub use behavior_tree::{
    Action, BehaviorNode, Condition, MissionContext, NodeStatus, Selector, Sequence,
};
pub use dwa::{DwaConfig, DwaPlanner};
pub use grid::{CellState, GridCoord, OccupancyGrid, StepFeasibilityConfig, TerrainTransition};
pub use mapper::{MapperConfig, OccupancyMapper};
