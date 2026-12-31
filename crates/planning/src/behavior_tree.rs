//! System 2 Behavior Tree skeleton for high-level mission execution and recovery.

use serde::{Deserialize, Serialize};

/// Result returned when ticking a Behavior Tree node.
#[derive(Copy, Clone, Debug, Eq, PartialEq, Hash, Serialize, Deserialize)]
pub enum NodeStatus {
    Success,
    Failure,
    Running,
}

/// Core Behavior Tree node trait parameterized over a shared mission context.
pub trait BehaviorNode<Ctx> {
    fn tick(&mut self, ctx: &mut Ctx) -> NodeStatus;
}

/// Runs children in order until one fails or returns `Running`.
pub struct Sequence<Ctx> {
    children: Vec<Box<dyn BehaviorNode<Ctx> + Send>>,
}

impl<Ctx> Default for Sequence<Ctx> {
    fn default() -> Self {
        Self::new(Vec::new())
    }
}

impl<Ctx> Sequence<Ctx> {
    pub fn new(children: Vec<Box<dyn BehaviorNode<Ctx> + Send>>) -> Self {
        Self { children }
    }
}

impl<Ctx> BehaviorNode<Ctx> for Sequence<Ctx> {
    fn tick(&mut self, ctx: &mut Ctx) -> NodeStatus {
        for child in &mut self.children {
            match child.tick(ctx) {
                NodeStatus::Success => continue,
                other => return other,
            }
        }
        NodeStatus::Success
    }
}

/// Runs children in order until one succeeds or returns `Running` (fallback node).
pub struct Selector<Ctx> {
    children: Vec<Box<dyn BehaviorNode<Ctx> + Send>>,
}

impl<Ctx> Default for Selector<Ctx> {
    fn default() -> Self {
        Self::new(Vec::new())
    }
}

impl<Ctx> Selector<Ctx> {
    pub fn new(children: Vec<Box<dyn BehaviorNode<Ctx> + Send>>) -> Self {
        Self { children }
    }
}

impl<Ctx> BehaviorNode<Ctx> for Selector<Ctx> {
    fn tick(&mut self, ctx: &mut Ctx) -> NodeStatus {
        for child in &mut self.children {
            match child.tick(ctx) {
                NodeStatus::Failure => continue,
                other => return other,
            }
        }
        NodeStatus::Failure
    }
}

/// Predicate leaf returning `Success` when `predicate(ctx)` is `true`.
pub struct Condition<F> {
    predicate: F,
}

impl<F> Condition<F> {
    pub const fn new(predicate: F) -> Self {
        Self { predicate }
    }
}

impl<Ctx, F> BehaviorNode<Ctx> for Condition<F>
where
    F: FnMut(&Ctx) -> bool,
{
    fn tick(&mut self, ctx: &mut Ctx) -> NodeStatus {
        if (self.predicate)(ctx) {
            NodeStatus::Success
        } else {
            NodeStatus::Failure
        }
    }
}

/// Action leaf delegating execution directly to a closure.
pub struct Action<F> {
    run: F,
}

impl<F> Action<F> {
    pub const fn new(run: F) -> Self {
        Self { run }
    }
}

impl<Ctx, F> BehaviorNode<Ctx> for Action<F>
where
    F: FnMut(&mut Ctx) -> NodeStatus,
{
    fn tick(&mut self, ctx: &mut Ctx) -> NodeStatus {
        (self.run)(ctx)
    }
}

/// Shared high-level mission state ticked by System 2.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct MissionContext {
    pub has_goal: bool,
    pub battery_ok: bool,
    pub stairs_ahead: bool,
    pub path_blocked: bool,
    pub requested_stair_mode: bool,
    pub return_to_dock: bool,
    pub recovery_attempts: u32,
}

/// Builds a safety-first default mission Behavior Tree:
/// 1. If battery is low, request dock return.
/// 2. Else if a goal exists and path is clear, navigate (enabling stair mode when stairs are detected).
/// 3. Else increment recovery attempts.
pub fn build_default_mission_tree() -> Selector<MissionContext> {
    let low_battery_dock = Sequence::new(vec![
        Box::new(Condition::new(|ctx: &MissionContext| !ctx.battery_ok)),
        Box::new(Action::new(|ctx: &mut MissionContext| {
            ctx.return_to_dock = true;
            ctx.requested_stair_mode = false;
            NodeStatus::Success
        })),
    ]);

    let navigate = Sequence::new(vec![
        Box::new(Condition::new(|ctx: &MissionContext| {
            ctx.has_goal && !ctx.path_blocked
        })),
        Box::new(Action::new(|ctx: &mut MissionContext| {
            ctx.return_to_dock = false;
            ctx.requested_stair_mode = ctx.stairs_ahead;
            NodeStatus::Running
        })),
    ]);

    let recover = Action::new(|ctx: &mut MissionContext| {
        ctx.recovery_attempts = ctx.recovery_attempts.saturating_add(1);
        NodeStatus::Running
    });

    Selector::new(vec![
        Box::new(low_battery_dock),
        Box::new(navigate),
        Box::new(recover),
    ])
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn default_mission_tree_handles_battery_stairs_and_recovery() {
        let mut tree = build_default_mission_tree();

        // Low battery triggers dock return.
        let mut ctx = MissionContext {
            has_goal: true,
            battery_ok: false,
            stairs_ahead: true,
            ..MissionContext::default()
        };
        assert_eq!(tree.tick(&mut ctx), NodeStatus::Success);
        assert!(ctx.return_to_dock);
        assert!(!ctx.requested_stair_mode);

        // Healthy battery with stairs ahead activates stair mode.
        ctx.battery_ok = true;
        assert_eq!(tree.tick(&mut ctx), NodeStatus::Running);
        assert!(!ctx.return_to_dock);
        assert!(ctx.requested_stair_mode);

        // Blocked path triggers recovery counter.
        ctx.path_blocked = true;
        assert_eq!(tree.tick(&mut ctx), NodeStatus::Running);
        assert_eq!(ctx.recovery_attempts, 1);
    }
}
