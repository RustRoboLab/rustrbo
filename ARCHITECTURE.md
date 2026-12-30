# RustRbo Architecture

> **Zero-panic, single-binary autonomy stack in Rust — built for real hardware (wheeled & quadruped stair-climbing robots), not just simulation.**

## 1. Design Principles

1. **Production-Ready Over Lab Demo**: Determinism, graceful degradation, hardware fault recovery, blackbox recording, and strict startup configuration validation are first-class features from day one.
2. **Zero-Panic Hot Path**: Every production crate denies `clippy::unwrap_used`, `clippy::expect_used`, and `clippy::panic` outside unit tests.
3. **Zero-Allocation System 0**: `rustrbo-core` compiles cleanly under `#![no_std]` (`--no-default-features`). Hot-path buffers (`LaserScan`, `PerceptionFrame`) use fixed-capacity stack/inline arrays.
4. **Locomotion-Agnostic Autonomy**: High-level planning, safety, and estimation operate on SI physical units and abstract `LocomotionCommand` / `LocomotionController` contracts. The same runtime drives either a low-cost **differential-drive wheeled rover** or a **12-DOF BLDC CAN quadruped capable of climbing stairs**.
5. **Hybrid AI (Safety Never Depends on ML)**: ML/AI handles perception, scene semantics, and mission reasoning. Classical deterministic Rust owns PID/FOC control, kinematics, collision bounds, watchdogs, and emergency stop.

## 2. Multi-Rate Execution Model

| Layer | Rate | Runtime | Crates | Responsibilities |
| :--- | :--- | :--- | :--- | :--- |
| **System 0 (Hard/Firm RT)** | 50–100+ Hz | Deterministic fixed-timestep loop (`no_std` / zero-alloc) | `core`, `safety`, `control`, `estimation`, `hal` | Actuator commands, odometry/EKF, sensor watchdogs, tilt/battery limits, emergency stop |
| **System 1 (Soft RT)** | 10–30 Hz | Async Tokio tasks (bounded drop-oldest channels) | `perception-ai`, `planning`, `blackbox`, `telemetry` | ONNX/ML inference, A*/DWA path planning, stair feasibility, MCAP recording, HTTP/WS dashboard |
| **System 2 (Reasoning)** | 0.1–2 Hz | Async Tokio / on-demand | `planning` (Behavior Tree) | Mission execution, recovery behaviors, high-level operator/VLM hooks |

If System 1 or System 2 stalls, overheats, or emits low-confidence results, System 0 continues running safely and transitions to a degraded/cautious mode or `EmergencyStop`.

## 3. Workspace Crate Dependency Graph

```mermaid
flowchart TD
    core["rustrbo-core (no_std contracts & SI types)"]
    config["rustrbo-config (TOML schema & validation)"]
    safety["rustrbo-safety (FSM, watchdogs, invariants)"]
    control["rustrbo-control (DiffDrive & Quadruped IK/Gait/PID)"]
    estimation["rustrbo-estimation (Odometry & EKF)"]
    planning["rustrbo-planning (Grid, A*, DWA, Stairs, BT)"]
    perception["rustrbo-perception-ai (InferenceEngine, drop-oldest, ort)"]
    blackbox["rustrbo-blackbox (MCAP record/replay & edge-case tags)"]
    hal["rustrbo-hal (Mock SIL, SocketCAN MIT, UART/RS485)"]
    telemetry["rustrbo-telemetry (Axum HTTP/WS live dashboard)"]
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

## 4. Locomotion Abstraction

- **`LocomotionMode::Wheeled`**: Differential drive with wheel velocity commands (`WheelCommand`), forward/inverse kinematics, wheel odometry, PID + anti-windup, and slew-rate limiting.
- **`LocomotionMode::Quadruped`**: 12-DOF legged robot (4 legs × 3 joints: `HipAbduction`, `Thigh`, `Calf`) targeting proprioceptive BLDC actuators with MIT/FOC control frames (`JointCommand { target_position, target_velocity, feedforward_torque, kp, kd }`) over Linux SocketCAN, plus contact-based odometry, trot/crawl gaits, and stair-climbing step-height & body-pitch adaptation.

## 5. Data Flywheel (Record & Replay)

`rustrbo-blackbox` writes sensor frames, state estimates, safety transitions, perception detections, and actuator commands to standard **MCAP** logs. Whenever:
- an AI detection falls in the uncertain band (e.g., `0.3 < confidence < 0.6`), or
- the Safety Supervisor intervenes (`EmergencyStop` / `Fault`),

the segment is automatically tagged as an **edge case** for offline replay, CI regression testing, and future model fine-tuning (in a separate Python/PyTorch training repo when needed).
