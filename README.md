# RustRbo — RustRoboLab

> **Zero-panic, single-binary autonomy stack in Rust — built for real hardware (wheeled `DiffDrive` & 12-DOF stair-climbing `Quadruped`), not just simulation.**

Part of the **RustRoboLab** open-source robotics initiative (following the engineering philosophy of [RustSpaceLab](https://github.com/RustSpaceLab)).

## Core Guarantees

- **Zero-Panic Production Code**: Every production crate enforces `#![cfg_attr(not(test), deny(clippy::unwrap_used, clippy::expect_used, clippy::panic))]`.
- **`no_std` & Zero-Allocation Hot Paths**: `rustrbo-core`, `rustrbo-safety`, `rustrbo-control`, `rustrbo-estimation`, and `rustrbo-hal` compile cleanly under `--no-default-features` with zero heap allocation per tick.
- **Strongly-Typed SI Units**: All physical quantities use compile-time-distinct newtypes (`Meters`, `Radians`, `MetersPerSecond`, `RadiansPerSecond`, `MetersPerSecondSq`, `NewtonMeters`, `Volts`, `Amperes`, `Seconds`, `TimestampNs`).
- **Locomotion-Agnostic Autonomy**: One `LocomotionController` contract drives both low-cost differential-drive wheeled rovers and 12-DOF BLDC CAN quadrupeds capable of climbing stairs.
- **Hybrid AI (Safety Never Depends on ML)**: Classical deterministic Rust owns PID/FOC control, kinematics, collision bounds, watchdogs, and emergency stop. ML/AI runs asynchronously in System 1 with automatic fallback to LiDAR-only mode.
- **MCAP v0 Data Flywheel**: Pure-Rust async blackbox records telemetry to standard MCAP files and automatically tags uncertain AI detections and safety interventions for offline replay and training.

## Architecture

```mermaid
flowchart TD
    hal["rustrbo-hal (no_std: Mock SIL, SocketCAN MIT, UART/RS485)"]
    est["rustrbo-estimation (no_std: Wheel/Legged Odometry & EKF)"]
    saf["rustrbo-safety (no_std: FSM, Watchdogs, Invariants)"]
    ctl["rustrbo-control (no_std: DiffDrive PID & Quadruped 3-DOF IK/Stairs)"]
    plan["rustrbo-planning (Grid, A*, DWA, Stair Checks, Behavior Tree)"]
    ai["rustrbo-perception-ai (Drop-oldest Worker, Mock & ONNX hook)"]
    bb["rustrbo-blackbox (Async MCAP v0 Recorder/Replayer & Edge-Case Tagger)"]
    tel["rustrbo-telemetry (Axum HTTP/WS Dashboard)"]
    rt["rustrbo-runtime (Single-binary CLI)"]

    hal --> est --> saf --> ctl --> hal
    plan --> rt
    ai --> rt
    bb --> rt
    tel --> rt
    rt --> saf
```

| Layer | Rate | Runtime | Crates | Responsibilities |
| :--- | :--- | :--- | :--- | :--- |
| **System 0 (Hard/Firm RT)** | 50–100+ Hz | Deterministic fixed-timestep (`no_std` / zero-alloc) | `core`, `safety`, `control`, `estimation`, `hal` | Actuator commands, odometry/EKF, watchdogs, tilt/battery limits, emergency stop |
| **System 1 (Soft RT)** | 10–30 Hz | Async Tokio (bounded drop-oldest channels) | `perception-ai`, `planning`, `blackbox`, `telemetry` | ONNX/ML inference, A*/DWA path planning, stair feasibility, MCAP recording, HTTP/WS dashboard |
| **System 2 (Reasoning)** | 0.1–2 Hz | Async Tokio / on-demand | `planning` (Behavior Tree) | Mission execution, recovery behaviors, high-level operator/VLM hooks |

## Workspace Crates

| Crate | Layer | `no_std` | Status | Responsibility |
| :--- | :--- | :---: | :---: | :--- |
| `rustrbo-core` | System 0 | Yes | Complete (M1) | SI units, geometry, locomotion contracts, fixed-capacity sensor frames, traits |
| `rustrbo-config` | Startup | No | Complete (M2) | Typed TOML schema + startup validation (`configs/robot_sim_*.toml`) |
| `rustrbo-safety` | System 0 | Yes | Complete (M2) | FSM (`Init`, `Idle`, `Autonomous`, `ManualOverride`, `EmergencyStop`, `Fault`), watchdogs, clamping |
| `rustrbo-control` | System 0 | Yes | Complete (M3) | DiffDrive PID/kinematics + Quadruped 3-DOF analytical IK/FK, trot/crawl/stair-climb gaits, MIT FOC commands |
| `rustrbo-estimation` | System 0 | Yes | Complete (M4) | Wheel odometry, legged contact odometry, stack-allocated 5-state EKF |
| `rustrbo-planning` | System 1/2 | No | Complete (M5) | Occupancy grid with elevation/stair checks, A*, DWA with surface clearance, Behavior Tree skeleton |
| `rustrbo-blackbox` | System 1 | No | Complete (M6) | Async pure-Rust MCAP v0 recorder/replayer + automatic edge-case tagging |
| `rustrbo-perception-ai` | System 1 | No | Complete (M7) | Async `InferenceEngine` worker with drop-oldest channel, mock + `--features onnx` hook |
| `rustrbo-hal` | System 0 | Yes | Complete (M8) | Mock SIL backend, 8-byte MIT BLDC CAN frame pack/unpack, UART/RS485 codec & reconnect FSM |
| `rustrbo-telemetry` | System 1 | No | Complete (M9) | Lightweight Axum HTTP/WebSocket live diagnostics dashboard (`/`, `/health`, `/state`, `/ws`) |
| `rustrbo-runtime` | Binary | No | Complete (M10) | Single-binary `rustrbo` runtime + headless SIL integration test suite |

## Quickstart

```bash
# Run headless wheeled DiffDrive simulation and record MCAP blackbox
cargo run -p rustrbo-runtime -- \
  --config configs/robot_sim_diffdrive.toml \
  --sim-steps 200 \
  --record run.mcap

# Replay and verify the recorded MCAP log
cargo run -p rustrbo-runtime -- --replay run.mcap

# Run quadruped simulation with live HTTP/WebSocket dashboard
cargo run -p rustrbo-runtime -- \
  --config configs/robot_sim_quadruped.toml \
  --sim-steps 300 \
  --telemetry
```

## Verification

```bash
cargo fmt --all -- --check
cargo check -p rustrbo-core --no-default-features
cargo check -p rustrbo-safety --no-default-features
cargo check -p rustrbo-control --no-default-features
cargo check -p rustrbo-estimation --no-default-features
cargo check -p rustrbo-hal --no-default-features
cargo check -p rustrbo-perception-ai --features onnx
cargo clippy --workspace --all-targets -- -D warnings
cargo test --workspace
```

## Hardware BOM (Target Platforms)

### 1. Low-Cost Wheeled MVP (`DiffDrive`, ~500–900 PLN)
| Component | Example | Purpose |
| :--- | :--- | :--- |
| Compute | Raspberry Pi 5 (ARM64 Linux) | Single-binary `rustrbo` runtime |
| MCU Bridge | ESP32 via UART/USB | Hardware watchdog, quadrature encoders, motor PWM |
| Actuators | 2× DC gear motors with encoders | Differential drive locomotion |
| LiDAR | LD19 or RPLidar C1 (2D) | Obstacle detection & safety stop |
| IMU | BNO085 / MPU6050 (I2C/UART) | Attitude & yaw rate for EKF |

### 2. Stair-Climbing Quadruped (`12-DOF BLDC CAN`, DIY ~6,000–12,000 PLN)
| Component | Example | Purpose |
| :--- | :--- | :--- |
| Actuators | 12× proprioceptive BLDC + planetary gearbox (MIT CAN) | 3-DOF per leg (`HipAbduction`, `Thigh`, `Calf`) |
| Bus | Linux SocketCAN interface (`can0`, 1 Mbps) | Low-latency 8-byte MIT FOC frames (`rustrbo-hal`) |
| Compute | Raspberry Pi 5 or Jetson Orin Nano | System 0 loop + System 1 ONNX perception |
| Power | 6S–8S LiPo + BMS + power distribution | High peak torque delivery |
| Perception | 2D/3D LiDAR + depth camera + IMU | Stair detection, pitch stabilization, EKF |

*(Alternatively, an EDU-tier quadruped platform such as Unitree Go2 EDU provides proven stair-capable mechanics with open low-level joint access.)*

## Documentation

- [ARCHITECTURE.md](ARCHITECTURE.md) — system layers, crate graph, locomotion abstraction, data flywheel
- [ROADMAP.md](ROADMAP.md) — 11-milestone delivery checklist (all complete)
- [PROGRESS.md](PROGRESS.md) — verified milestone log and test counts
- [AGENTS.md](AGENTS.md) — strict engineering, zero-panic, `no_std`, and unit rules
- Sample configs: [configs/robot_sim_diffdrive.toml](configs/robot_sim_diffdrive.toml) and [configs/robot_sim_quadruped.toml](configs/robot_sim_quadruped.toml)

## License

Dual-licensed under either **MIT** or **Apache-2.0**, at your option.
