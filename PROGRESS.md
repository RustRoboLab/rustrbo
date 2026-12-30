# RustRbo Progress Log

Tracks completed milestones, verification commands, and the next scheduled milestone.

## Status

- **Last Completed**: Milestone 2 (`rustrbo-config` + `rustrbo-safety` + sample TOMLs)
- **Next Milestone**: Milestone 3 (`rustrbo-control` — DiffDrive & Quadruped IK/Gait/Stairs)

## Log

### Milestone 2 — Completed (2026-12-31)
- Added `thiserror` and `toml` to root workspace dependencies.
- Implemented `crates/config` (`rustrbo-config`) with strongly-typed TOML schema (`RobotConfig`, `MotionLimits`, `SafetyConfig`, `SensorExtrinsics`, `HardwareConfig`, `DiffDriveConfig`, `QuadrupedConfig`, `PidConfig`) and strict startup validation covering SI bounds, cross-field geometry invariants, transport requirements, and mode-specific sections.
- Added sample robot configurations: `configs/robot_sim_diffdrive.toml` and `configs/robot_sim_quadruped.toml`.
- Implemented `#![no_std]` zero-alloc `crates/safety` (`rustrbo-safety`) with `SafetySupervisor` FSM (`Init`, `Idle`, `Autonomous`, `ManualOverride`, `EmergencyStop`, `Fault`), sensor/heartbeat watchdogs, tilt/battery/over-current/collision invariants, command clamping, and non-finite rejection.
- Verification:
  - `cargo check -p rustrbo-core --no-default-features` — PASS
  - `cargo clippy --workspace --all-targets -- -D warnings` — PASS (0 warnings)
  - `cargo test --workspace` — PASS (21 passed: 9 core, 6 config, 6 safety; 0 failed)
- Next milestone: **Milestone 3** (`rustrbo-control`).

### Milestone 1 — Completed (2026-12-31)
- Initialized 11-crate Cargo Workspace (`core`, `config`, `safety`, `control`, `estimation`, `planning`, `perception-ai`, `blackbox`, `hal`, `telemetry`, `runtime` binary `rustrbo`).
- Added `ARCHITECTURE.md`, `AGENTS.md`, `ROADMAP.md`, `PROGRESS.md`, and updated `.gitignore`.
- Implemented `#![no_std]` `rustrbo-core` with strongly-typed SI units, geometry helpers, locomotion-agnostic contracts (DiffDrive & 12-DOF BLDC CAN Quadruped), fixed-capacity `LaserScan` & `PerceptionFrame` with custom `no_std` `serde`, safety FSM types, and subsystem traits.
- Verification:
  - `cargo check -p rustrbo-core --no-default-features` — PASS
  - `cargo check --workspace --all-targets` — PASS
  - `cargo clippy --workspace --all-targets -- -D warnings` — PASS (0 warnings)
  - `cargo test --workspace` — PASS (9 passed, 0 failed)
- Note: `thiserror` was omitted from root `Cargo.toml` for now to satisfy Cargo 1.101 `unused_workspace_dependencies` warning; add it in Milestone 2 when used.
- Next milestone: **Milestone 2** (`rustrbo-config` + `rustrbo-safety`).
