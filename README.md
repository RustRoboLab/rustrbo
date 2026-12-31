# RustRbo — RustRoboLab

> **Zero-panic, single-binary autonomy stack in Rust — built for real hardware (wheeled `DiffDrive` & 12-DOF stair-climbing `Quadruped`), not just simulation.**

Part of the **RustRoboLab** open-source robotics initiative (following the engineering philosophy of [RustSpaceLab](https://github.com/RustSpaceLab)).

## Core Guarantees

- **Zero-Panic Production Code**: Every production crate enforces `#![cfg_attr(not(test), deny(clippy::unwrap_used, clippy::expect_used, clippy::panic))]`.
- **`no_std` & Zero-Allocation Hot Paths**: `rustrbo-core`, `rustrbo-safety`, `rustrbo-control`, `rustrbo-estimation`, and `rustrbo-hal` compile cleanly under `--no-default-features` with zero heap allocation per tick.
- **Strongly-Typed SI Units**: All physical quantities use compile-time-distinct newtypes (`Meters`, `Radians`, `MetersPerSecond`, `RadiansPerSecond`, `MetersPerSecondSq`, `NewtonMeters`, `Volts`, `Amperes`, `Seconds`, `TimestampNs`).
- **Locomotion-Agnostic Autonomy**: One `LocomotionController` contract drives both low-cost differential-drive wheeled rovers and 12-DOF BLDC CAN quadrupeds capable of climbing stairs (with zero-impact swing trajectories, IMU PD body balance, and stair contact adaptation).
- **Hybrid AI (Safety Never Depends on ML)**: Classical deterministic Rust owns PID/FOC control, kinematics, collision bounds, watchdogs, and emergency stop. ML/AI runs asynchronously in System 1 with automatic fallback to LiDAR-only mode.
- **MCAP v0 Data Flywheel & Interoperability**: Pure-Rust async blackbox records telemetry to standard MCAP files with automatic edge-case tagging, while `rustrbo-bridge` maps canonical `/rt/*` topics to Zenoh / ROS 2 JSON codecs.

## Architecture

```mermaid
flowchart TD
    hal["rustrbo-hal (no_std: Mock SIL, SocketCAN MIT, LD19, WT901, UART)"]
    est["rustrbo-estimation (no_std: Odometry, EKF, Correlative ScanMatcher)"]
    saf["rustrbo-safety (no_std: FSM, Watchdogs, Invariants)"]
    ctl["rustrbo-control (no_std: DiffDrive PID, Quadruped IK & Balance)"]
    plan["rustrbo-planning (Grid, OccupancyMapper, A*, DWA, Behavior Tree)"]
    ai["rustrbo-perception-ai (Drop-oldest Worker, Mock & ONNX hook)"]
    bb["rustrbo-blackbox (Async MCAP v0 Recorder/Replayer & Edge-Case Tagger)"]
    tel["rustrbo-telemetry (Axum HTTP/WS Canvas Console & Operator REST API)"]
    br["rustrbo-bridge (Zenoh / ROS 2 Canonical Topics & JSON Codecs)"]
    rt["rustrbo-runtime (Single-binary CLI & Dynamic SIL Suite)"]

    hal --> est --> saf --> ctl --> hal
    plan --> rt
    ai --> rt
    bb --> rt
    tel --> rt
    br -.-> rt
    rt --> saf
```

| Layer | Rate | Runtime | Crates | Responsibilities |
| :--- | :--- | :--- | :--- | :--- |
| **System 0 (Hard/Firm RT)** | 50–100+ Hz | Deterministic fixed-timestep (`no_std` / zero-alloc) | `core`, `safety`, `control`, `estimation`, `hal` | Actuator commands, LD19/WT901 codecs, odometry/EKF/scan matching, balance control, watchdogs, emergency stop |
| **System 1 (Soft RT)** | 10–30 Hz | Async Tokio (bounded drop-oldest channels) | `perception-ai`, `planning`, `blackbox`, `telemetry`, `bridge` | ONNX/ML inference, Bayesian mapping, A*/DWA planning, MCAP recording, `<canvas>` dashboard & REST teleop, Zenoh/ROS 2 bridge |
| **System 2 (Reasoning)** | 0.1–2 Hz | Async Tokio / on-demand | `planning` (Behavior Tree) | Mission execution, recovery behaviors, high-level operator/VLM hooks |

## Workspace Crates (12 Crates)

| Crate | Layer | `no_std` | Status | Responsibility |
| :--- | :--- | :---: | :---: | :--- |
| `rustrbo-core` | System 0 | Yes | Complete (M1) | SI units, geometry, locomotion contracts, fixed-capacity sensor frames, traits |
| `rustrbo-config` | Startup | No | Complete (M2) | Typed TOML schema + startup validation (`configs/robot_sim_*.toml`) |
| `rustrbo-safety` | System 0 | Yes | Complete (M2) | FSM (`Init`, `Idle`, `Autonomous`, `ManualOverride`, `EmergencyStop`, `Fault`), watchdogs, clamping |
| `rustrbo-control` | System 0 | Yes | Complete (M3, M14) | DiffDrive PID/kinematics + Quadruped 3-DOF IK/FK, zero-impact swing, IMU PD `BodyBalanceController`, `StairContactAdapter` |
| `rustrbo-estimation` | System 0 | Yes | Complete (M4, M13) | Wheel & legged contact odometry, 5-state EKF, 2D correlative `ScanMatcher` |
| `rustrbo-planning` | System 1/2 | No | Complete (M5, M13) | Elevation-aware occupancy grid, log-odds Bresenham `OccupancyMapper`, A*, DWA, Behavior Tree |
| `rustrbo-blackbox` | System 1 | No | Complete (M6) | Async pure-Rust MCAP v0 recorder/replayer + automatic edge-case tagging |
| `rustrbo-perception-ai` | System 1 | No | Complete (M7) | Async `InferenceEngine` worker with drop-oldest channel, mock + `--features onnx` hook |
| `rustrbo-hal` | System 0 | Yes | Complete (M8, M12, M17) | Mock SIL (dynamic obstacles & noise), MIT BLDC CAN + `CanBus`/`LoopbackCanBus`, LD19 LiDAR & WT901 IMU codecs, UART FSM |
| `rustrbo-telemetry` | System 1 | No | Complete (M9, M15) | Axum HTTP/WS server, HTML5 `<canvas>` 2D LiDAR/path viewer, operator REST API (`/api/estop`, `/api/reset`, `/api/mode`, `/api/teleop`) |
| `rustrbo-bridge` | System 1 | No | Complete (M16) | Zenoh / ROS 2 bridge with canonical `/rt/*` topics, JSON/envelope codecs, `LoopbackTransport`, `--features zenoh` hook |
| `rustrbo-runtime` | Binary | No | Complete (M10, M17) | Single-binary `rustrbo` CLI (`--scenario`, `--export-csv`, `--record`, `--replay`, `--telemetry`) + 8 SIL integration tests |

## Quickstart

```bash
# Run corridor scenario with live LiDAR mapping, CSV export, and MCAP recording
cargo run -p rustrbo-runtime -- \
  --config configs/robot_sim_diffdrive.toml \
  --scenario corridor \
  --sim-steps 400 \
  --record run.mcap \
  --export-csv run.csv

# Run dynamic obstacle avoidance with reproducible sensor noise
cargo run -p rustrbo-runtime -- \
  --config configs/robot_sim_diffdrive.toml \
  --scenario dynamic-obstacle \
  --sim-steps 450

# Run IMU-stabilized quadruped stair climb with live HTTP/WS canvas console
cargo run -p rustrbo-runtime -- \
  --config configs/robot_sim_quadruped.toml \
  --scenario stairs \
  --sim-steps 400 \
  --telemetry

# Test LiDAR dropout safety fault trigger
cargo run -p rustrbo-runtime -- \
  --config configs/robot_sim_diffdrive.toml \
  --scenario lidar-dropout \
  --sim-steps 100

# Replay and verify a recorded MCAP blackbox log
cargo run -p rustrbo-runtime -- --replay run.mcap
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
cargo check -p rustrbo-bridge --features zenoh
cargo clippy --workspace --all-targets -- -D warnings
cargo clippy -p rustrbo-bridge --all-targets --features zenoh -- -D warnings
cargo test --workspace
cargo test -p rustrbo-bridge --features zenoh
```

## Hardware BOM (Target Platforms)

### 1. Low-Cost Wheeled MVP (`DiffDrive`, ~500–900 PLN)
| Component | Example | Purpose |
| :--- | :--- | :--- |
| Compute | Raspberry Pi 5 (ARM64 Linux) | Single-binary `rustrbo` runtime |
| MCU Bridge | ESP32 via UART/USB | Hardware watchdog, quadrature encoders, motor PWM |
| Actuators | 2× DC gear motors with encoders | Differential drive locomotion |
| LiDAR | LD19 or RPLidar C1 (2D) | Obstacle detection, live mapping, safety stop |
| IMU | WitMotion WT901 (UART) / BNO085 | Attitude & yaw rate for EKF |

### 2. Stair-Climbing Quadruped (`12-DOF BLDC CAN`, DIY ~6,000–12,000 PLN)
| Component | Example | Purpose |
| :--- | :--- | :--- |
| Actuators | 12× proprioceptive BLDC + planetary gearbox (MIT CAN) | 3-DOF per leg (`HipAbduction`, `Thigh`, `Calf`) |
| Bus | Linux SocketCAN interface (`can0`, 1 Mbps) | Low-latency 8-byte MIT FOC frames (`rustrbo-hal`) |
| Compute | Raspberry Pi 5 or Jetson Orin Nano | System 0 loop + System 1 ONNX perception |
| Power | 6S–8S LiPo + BMS + power distribution | High peak torque delivery |
| Perception | 2D/3D LiDAR + depth camera + WT901 IMU | Stair detection, pitch stabilization, EKF |

*(Alternatively, an EDU-tier quadruped platform such as Unitree Go2 EDU provides proven stair-capable mechanics with open low-level joint access.)*

## Documentation

- [docs/HARDWARE_BRINGUP.md](docs/HARDWARE_BRINGUP.md) — 15-minute RPi 5 / Jetson bring-up, `udev` rules, SocketCAN, `systemd`, safety pre-flight checklist
- [ARCHITECTURE.md](ARCHITECTURE.md) — system layers, crate graph, locomotion abstraction, Phase 2 subsystems, data flywheel
- [ROADMAP.md](ROADMAP.md) — 18/18 milestones complete (Phase 1 & Phase 2)
- [PROGRESS.md](PROGRESS.md) — verified milestone log and test counts
- [AGENTS.md](AGENTS.md) — strict engineering, zero-panic, `no_std`, and unit rules
- Sample configs: [configs/robot_sim_diffdrive.toml](configs/robot_sim_diffdrive.toml) and [configs/robot_sim_quadruped.toml](configs/robot_sim_quadruped.toml)

## License

Dual-licensed under either **MIT** or **Apache-2.0**, at your option.
