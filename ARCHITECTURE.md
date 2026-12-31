# RustRbo Architecture

> **Zero-panic, single-binary autonomy stack in Rust — built for real hardware (wheeled & quadruped stair-climbing robots), not just simulation.**

## 1. Design Principles

1. **Production-Ready Over Lab Demo**: Determinism, graceful degradation, hardware fault recovery, blackbox recording, strict startup configuration validation, and deployment automation are first-class features.
2. **Zero-Panic Hot Path**: Every production crate denies `clippy::unwrap_used`, `clippy::expect_used`, and `clippy::panic` outside unit tests.
3. **Zero-Allocation System 0**: `rustrbo-core`, `rustrbo-safety`, `rustrbo-control`, `rustrbo-estimation`, and `rustrbo-hal` compile cleanly under `#![no_std]` (`--no-default-features`). Hot-path buffers (`LaserScan`, `PerceptionFrame`) use fixed-capacity stack/inline arrays.
4. **Locomotion-Agnostic Autonomy**: High-level planning, safety, and estimation operate on SI physical units and abstract `LocomotionCommand` / `LocomotionController` contracts. The same runtime drives either a low-cost **differential-drive wheeled rover** or a **12-DOF BLDC CAN quadruped capable of climbing stairs**.
5. **Hybrid AI (Safety Never Depends on ML)**: ML/AI handles perception, scene semantics, and mission reasoning. Classical deterministic Rust owns PID/FOC control, kinematics, collision bounds, watchdogs, and emergency stop.

## 2. Multi-Rate Execution Model

| Layer | Rate | Runtime | Crates | Responsibilities |
| :--- | :--- | :--- | :--- | :--- |
| **System 0 (Hard/Firm RT)** | 50–100+ Hz | Deterministic fixed-timestep loop (`no_std` / zero-alloc) | `core`, `safety`, `control`, `estimation`, `hal` | Actuator commands, LD19/WT901 codecs, odometry/EKF/scan matching, balance control, watchdogs, tilt/battery limits, emergency stop |
| **System 1 (Soft RT)** | 10–30 Hz | Async Tokio tasks (bounded drop-oldest channels) | `perception-ai`, `planning`, `blackbox`, `telemetry`, `bridge` | ONNX/ML inference, Bayesian mapping, A*/DWA planning, MCAP recording, `<canvas>` dashboard & REST teleop, Zenoh/ROS 2 bridge |
| **System 2 (Reasoning)** | 0.1–2 Hz | Async Tokio / on-demand | `planning` (Behavior Tree) | Mission execution, recovery behaviors, high-level operator/VLM hooks |

If System 1 or System 2 stalls, overheats, or emits low-confidence results, System 0 continues running safely and transitions to a degraded/cautious mode or `EmergencyStop`.

## 3. Workspace Crate Dependency Graph (12 Crates)

```mermaid
flowchart TD
    core["rustrbo-core (no_std contracts & SI types)"]
    config["rustrbo-config (TOML schema & validation)"]
    safety["rustrbo-safety (FSM, watchdogs, invariants)"]
    control["rustrbo-control (DiffDrive & Quadruped IK/Gait/Balance)"]
    estimation["rustrbo-estimation (Odometry, EKF, ScanMatcher)"]
    planning["rustrbo-planning (Grid, OccupancyMapper, A*, DWA, BT)"]
    perception["rustrbo-perception-ai (InferenceEngine, drop-oldest, ort)"]
    blackbox["rustrbo-blackbox (MCAP record/replay & edge-case tags)"]
    hal["rustrbo-hal (Mock SIL, SocketCAN MIT, LD19, WT901, UART)"]
    telemetry["rustrbo-telemetry (Axum HTTP/WS canvas & operator REST)"]
    bridge["rustrbo-bridge (Zenoh / ROS 2 canonical topics & JSON codecs)"]
    runtime["rustrbo-runtime (rustrbo single binary)"]

    config --> core
    safety --> core
    control --> core
    estimation --> core
    planning --> core
    perception --> core
    blackbox --> core
    hal --> core
    telemetry --> core
    bridge --> core

    runtime --> core
    runtime --> config
    runtime --> safety
    runtime --> control
    runtime --> estimation
    runtime --> planning
    runtime --> perception
    runtime --> blackbox
    runtime --> hal
    runtime --> telemetry
```

## 4. Locomotion Abstraction & Whole-Body Quadruped Dynamics

- **`LocomotionMode::Wheeled`**: Differential drive with wheel velocity commands (`WheelCommand`), forward/inverse kinematics, wheel odometry, PID + anti-windup, and slew-rate limiting.
- **`LocomotionMode::Quadruped`**: 12-DOF legged robot (4 legs × 3 joints: `HipAbduction`, `Thigh`, `Calf`) targeting proprioceptive BLDC actuators with MIT/FOC control frames (`JointCommand { target_position, target_velocity, feedforward_torque, kp, kd }`) over Linux SocketCAN, plus contact-based odometry, trot/crawl/stair-climb gaits, and Phase 2 whole-body dynamics (`crates/control/src/quadruped_dynamics.rs`):
  - **Zero-impact swing trajectory** (`zero_impact_swing_z`, `zero_impact_swing_vz`, `zero_impact_horizontal_blend`) guaranteeing zero lift-off and touchdown velocity (`z'(0) = z'(1) = 0`).
  - **`BodyBalanceController`**: IMU roll/pitch PD attitude stabilization adjusting per-leg virtual ground heights.
  - **`StairContactAdapter`**: per-leg early-touchdown latching (raised stair risers) and late-contact extension (drop-offs).

## 5. Phase 2 Hardware, SLAM & Interoperability Subsystems

- **Real Hardware Codecs (`rustrbo-hal`, `#![no_std]`)**:
  - LD19 47-byte 2D LiDAR decoder with CRC-8 (`0x4D`) and 360° degree-bin `Ld19ScanAssembler`.
  - WitMotion WT901 11-byte 9-axis IMU binary decoder (`0x51`/`0x52`/`0x53`) and 3-packet `Wt901Assembler`.
  - Hardware-independent `CanBus` trait with fixed-capacity FIFO `LoopbackCanBus`.
- **2D SLAM & Localization**:
  - `rustrbo-planning::OccupancyMapper`: incremental log-odds Bayesian occupancy mapping via integer Bresenham raytracing, exporting compact occupancy bytes (`0=free`, `1=occupied`, `2=unknown`).
  - `rustrbo-estimation::ScanMatcher` (`#![no_std]`): 2D correlative scan-to-map matcher refining `Pose2D` against an occupancy map view (`>= 80%` drift recovery).
- **Interactive Telemetry Console & Operator REST API (`rustrbo-telemetry`)**:
  - Embedded HTML5 `<canvas>` live 2D viewer rendering downsampled `lidar_xy`, `path_xy`, and robot heading.
  - Bounded `mpsc` operator command queue fed by `POST /api/estop`, `POST /api/reset`, `POST /api/mode`, and `POST /api/teleop`.
- **Zenoh / ROS 2 Interoperability Bridge (`rustrbo-bridge`)**:
  - Canonical `/rt/*` topics (`/rt/cmd_vel`, `/rt/odom`, `/rt/scan`, `/rt/imu`, `/rt/joint_states`, `/rt/safety/state`).
  - ROS 2-compatible JSON/envelope codecs with lossless `rustrbo-core` SI conversions, `PubSubTransport` trait, `LoopbackTransport`, and optional `--features zenoh` hook.

## 6. Data Flywheel (Record & Replay)

`rustrbo-blackbox` writes sensor frames, state estimates, safety transitions, perception detections, and actuator commands to standard **MCAP** logs. Whenever:
- an AI detection falls in the uncertain band (e.g., `0.3 < confidence < 0.6`), or
- the Safety Supervisor intervenes (`EmergencyStop` / `Fault`),

the segment is automatically tagged as an **edge case** for offline replay, CI regression testing, CSV export (`--export-csv`), and future model fine-tuning (in a separate Python/PyTorch training repo when needed).
