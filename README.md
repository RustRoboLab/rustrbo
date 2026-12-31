# RustRbo — RustRoboLab

> **Zero-panic, single-binary autonomy stack in Rust — built for real hardware (wheeled `DiffDrive` & 12-DOF stair-climbing `Quadruped`), not just simulation.**

Part of the **RustRoboLab** open-source robotics initiative (following the engineering philosophy of [RustSpaceLab](https://github.com/RustSpaceLab)).

## Core Guarantees

- **Zero-Panic Production Code**: Every production crate enforces `#![cfg_attr(not(test), deny(clippy::unwrap_used, clippy::expect_used, clippy::panic))]`.
- **`no_std` & Zero-Allocation Hot Paths**: `rustrbo-core`, `rustrbo-safety`, `rustrbo-control`, and `rustrbo-estimation` compile without heap allocation per tick (`rustrbo-core` verifies cleanly under `--no-default-features`).
- **Strongly-Typed SI Units**: All physical quantities use compile-time-distinct newtypes (`Meters`, `Radians`, `MetersPerSecond`, `RadiansPerSecond`, `MetersPerSecondSq`, `NewtonMeters`, `Volts`, `Amperes`, `Seconds`, `TimestampNs`).
- **Locomotion-Agnostic Autonomy**: One `LocomotionController` contract drives both low-cost differential-drive wheeled rovers and 12-DOF BLDC CAN quadrupeds capable of climbing stairs.
- **Hybrid AI (Safety Never Depends on ML)**: Classical deterministic Rust owns PID/FOC control, kinematics, collision bounds, watchdogs, and emergency stop. ML/AI runs asynchronously in System 1.
- **MCAP v0 Data Flywheel**: Pure-Rust async blackbox records telemetry to standard MCAP files and automatically tags uncertain AI detections and safety interventions for offline replay and training.

## Multi-Rate Architecture

| Layer | Rate | Runtime | Crates | Responsibilities |
| :--- | :--- | :--- | :--- | :--- |
| **System 0 (Hard/Firm RT)** | 50–100+ Hz | Deterministic fixed-timestep (`no_std` / zero-alloc) | `core`, `safety`, `control`, `estimation`, `hal` | Actuator commands, odometry/EKF, watchdogs, tilt/battery limits, emergency stop |
| **System 1 (Soft RT)** | 10–30 Hz | Async Tokio (bounded drop-oldest channels) | `perception-ai`, `planning`, `blackbox`, `telemetry` | ONNX/ML inference, A*/DWA path planning, stair feasibility, MCAP recording, HTTP/WS dashboard |
| **System 2 (Reasoning)** | 0.1–2 Hz | Async Tokio / on-demand | `planning` (Behavior Tree) | Mission execution, recovery behaviors, high-level operator/VLM hooks |

## Workspace Crates

| Crate | Layer | Status | Responsibility |
| :--- | :--- | :--- | :--- |
| `rustrbo-core` | System 0 | Implemented (M1) | `#![no_std]` SI units, geometry, locomotion contracts, fixed-capacity sensor frames, traits |
| `rustrbo-config` | Startup | Implemented (M2) | Typed TOML schema + startup validation (`configs/robot_sim_diffdrive.toml`, `configs/robot_sim_quadruped.toml`) |
| `rustrbo-safety` | System 0 | Implemented (M2) | `#![no_std]` FSM (`Init`, `Idle`, `Autonomous`, `ManualOverride`, `EmergencyStop`, `Fault`), watchdogs, clamping |
| `rustrbo-control` | System 0 | Implemented (M3) | `#![no_std]` DiffDrive PID/kinematics + Quadruped 3-DOF analytical IK/FK, trot/crawl/stair-climb gaits, MIT FOC commands |
| `rustrbo-estimation` | System 0 | Implemented (M4) | `#![no_std]` wheel odometry, legged contact odometry, stack-allocated 5-state EKF |
| `rustrbo-planning` | System 1/2 | Implemented (M5) | Occupancy grid with elevation/stair checks, A*, DWA with surface clearance, Behavior Tree skeleton |
| `rustrbo-blackbox` | System 1 | Implemented (M6) | Async pure-Rust MCAP v0 recorder/replayer + automatic edge-case tagging |
| `rustrbo-perception-ai` | System 1 | Planned (M7) | Async `InferenceEngine` worker with drop-oldest channel, mock + optional `ort` backend |
| `rustrbo-hal` | System 0 | Planned (M8) | Mock SIL backend, Linux SocketCAN MIT BLDC frame pack/unpack, UART/RS485 drivers |
| `rustrbo-telemetry` | System 1 | Planned (M9) | Lightweight Axum HTTP/WebSocket live diagnostics dashboard |
| `rustrbo-runtime` | Binary | Planned (M10) | Single-binary `rustrbo` runtime (`--config`, `--sim-steps`, `--record`, `--replay`) |

## Quickstart & Verification

```bash
# Verify no_std core
cargo check -p rustrbo-core --no-default-features

# Strict lint check across all crates and targets
cargo clippy --workspace --all-targets -- -D warnings

# Run all unit and async tests
cargo test --workspace

# Run the runtime entrypoint
cargo run -p rustrbo-runtime
```

## Documentation

- [ARCHITECTURE.md](ARCHITECTURE.md) — system layers, crate graph, locomotion abstraction, data flywheel
- [ROADMAP.md](ROADMAP.md) — 11-milestone delivery checklist
- [PROGRESS.md](PROGRESS.md) — verified milestone log and test counts
- [AGENTS.md](AGENTS.md) — strict engineering, zero-panic, `no_std`, and unit rules
- Sample configs: [configs/robot_sim_diffdrive.toml](configs/robot_sim_diffdrive.toml) and [configs/robot_sim_quadruped.toml](configs/robot_sim_quadruped.toml)

## License

Dual-licensed under either **MIT** or **Apache-2.0**, at your option.
