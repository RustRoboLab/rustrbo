# RustRbo Progress Log

Tracks completed milestones, verification commands, and the next scheduled milestone.

## Status

- **Last Completed**: Milestone 19 (Real Hardware Transport Pipelines — Phase 3 started)
- **Next Milestone**: Milestone 20 (`crates/sim-bridge` — 3D Physics Simulator Bridge)

## Log

### Milestone 19 — Completed (2026-12-31)
- Pushed all 12 Phase 1+2 commits to `origin/main` (`da332fe..691ffc9`).
- Launched **Phase 3** roadmap (Milestones 19–24) in `ROADMAP.md`: `#![no_std]` hardware pipelines, 3D physics simulator bridge (`rustrbo-sim-bridge`), semantic visual-LiDAR costmap fusion, online SLAM scan-matching loop, Pure Pursuit corner-rounding path follower, and fleet Prometheus `/metrics` + MCAP diagnostics.
- Extended `#![no_std]` zero-alloc `crates/hal` (`rustrbo-hal`):
  - `uart.rs`: added wire-framing constants (`UART_SYNC_0 = 0xAA`, `UART_SYNC_1 = 0x55`, `MAX_UART_WIRE_LEN`), `UartFrame::to_wire_bytes`, and `UartFrame::from_wire_bytes` with checksum validation.
  - `pipelines.rs`: added `SerialPort` trait, fixed-capacity ring-buffered `LoopbackSerialPort<N>`, resynchronizing streaming `Ld19SerialPipeline` & `Wt901SerialPipeline`, `QuadrupedCanBusController<B: CanBus>` (`enable_all`, `zero_all`, `poll_feedback`, 12-DOF MIT `Actuator::apply`, `MIT_DISABLE_MOTOR` E-STOP broadcast), and `DiffDriveUartController<P: SerialPort>`.
  - `lib.rs`: re-exported `pipelines` and wire-framing constants.
- Verification:
  - `cargo fmt --all -- --check` — PASS
  - `cargo check -p rustrbo-core --no-default-features` — PASS
  - `cargo check -p rustrbo-hal --no-default-features` — PASS
  - `cargo clippy --workspace --all-targets -- -D warnings` — PASS (0 warnings)
  - `cargo test --workspace` — PASS (101 passed: 9 core, 6 config, 6 safety, 13 control, 7 estimation, 10 planning, 4 blackbox, 4 perception-ai, 21 hal, 4 telemetry, 7 bridge, 2 runtime unit, 8 SIL integration; 0 failed)
- Next milestone: **Milestone 20** (`rustrbo-sim-bridge` 3D Physics Simulator Bridge).

### Milestone 18 — Completed (2026-12-31)
- Added `docs/HARDWARE_BRINGUP.md`: 15-minute deployment guide for Raspberry Pi 5 / Jetson Orin Nano covering release tarball install & `aarch64-unknown-linux-gnu` cross-compile, `udev` rules (`/dev/rustrbo-{lidar,imu,mcu}`), LD19/WT901/ESP32 UART & SocketCAN `can0` setup (including canonical 12-DOF motor ID table), `systemd` unit, live `<canvas>` console / REST API / Zenoh topics, and mandatory safety pre-flight checklist.
- Added `.github/workflows/release.yml`: tagged release matrix building `x86_64-unknown-linux-gnu` and `aarch64-unknown-linux-gnu` archives with SHA-256 checksums and publishing GitHub Releases via `softprops/action-gh-release@v2`.
- Updated `.github/workflows/ci.yml` to also verify `rustrbo-bridge --features zenoh` (`check`, `clippy -D warnings`, `test`).
- Updated `README.md` and `ARCHITECTURE.md` to reflect all 12 workspace crates, Phase 2 subsystems (`LD19`/`WT901` codecs, `OccupancyMapper`, `ScanMatcher`, `quadruped_dynamics`, `<canvas>` console & operator REST API, `rustrbo-bridge`), `--scenario`/`--export-csv` quickstart commands, and link to `docs/HARDWARE_BRINGUP.md`.
- Full CI Verification:
  - `cargo fmt --all -- --check` — PASS
  - `cargo check -p rustrbo-{core,safety,control,estimation,hal} --no-default-features` — PASS (all 5 `no_std` crates)
  - `cargo check -p rustrbo-perception-ai --features onnx` — PASS
  - `cargo check -p rustrbo-bridge --features zenoh` — PASS
  - `cargo clippy --workspace --all-targets -- -D warnings` — PASS (0 warnings)
  - `cargo clippy -p rustrbo-bridge --all-targets --features zenoh -- -D warnings` — PASS (0 warnings)
  - `cargo test --workspace` — PASS (95 passed: 9 core, 6 config, 6 safety, 13 control, 7 estimation, 10 planning, 4 blackbox, 4 perception-ai, 15 hal, 4 telemetry, 7 bridge, 2 runtime unit, 8 SIL integration; 0 failed)
  - `cargo test -p rustrbo-bridge --features zenoh` — PASS (8 passed, 0 failed)
- Recurring Phase 2 30-minute milestone cron (`task-531`) stopped upon completion of all 18 milestones.

### Milestone 17 — Completed (2026-12-31)
- Extended `#![no_std]` zero-alloc `crates/hal/src/mock.rs`:
  - Added `ObstacleRect::distance_to_point`, `DynamicObstacle` (bouncing deterministically within `bounds`), `MAX_DYNAMIC_OBSTACLES`, `SensorNoiseConfig` + SplitMix64 bounded pseudo-Gaussian `deterministic_noise`, `min_obstacle_clearance`, and quadruped body-twist integration + pitch compensation.
  - Updated `read_lidar` to raycast static and dynamic obstacles with optional reproducible range noise; updated `read_imu` and `read_wheel_odometry` with optional bounded noise.
  - Re-exported `DynamicObstacle`, `MAX_DYNAMIC_OBSTACLES`, and `SensorNoiseConfig` from `crates/hal/src/lib.rs`.
- Extended `crates/runtime`:
  - `cli.rs`: added `ScenarioKind` (`corridor|stairs|dynamic-obstacle|lidar-dropout`), `parse_scenario`, `--scenario`, and `--export-csv`.
  - `engine.rs`: added `SimulationScenario::from_preset`, `TelemetryCsvRow` + `export_csv`, `RunOptions` + `run_sil_with_options`, live `OccupancyMapper` updates, operator command queue draining (`EmergencyStop`, `ResetSafety`, `SetMode`, `Teleop`), live LiDAR-stamped local grid planning with blocked-waypoint skipping + braking-distance forward yield for dynamic obstacles, and IMU-stabilized quadruped stair climb (`BodyBalanceController` + `StairContactAdapter`).
  - `main.rs` & `lib.rs`: wired preset scenarios, CSV export, and `TelemetryState::with_commands` into `rustrbo` CLI binary and public exports.
- Added 4 Phase 2 SIL integration tests in `crates/runtime/tests/sil_harness.rs`:
  - `live_lidar_mapping_converges_free_and_occupied_cells`
  - `dynamic_obstacle_avoidance_without_collision`
  - `operator_estop_via_telemetry_api_halts_robot`
  - `imu_stabilized_quadruped_stair_climb`
- Verification:
  - `cargo fmt --all -- --check` — PASS
  - `cargo check -p rustrbo-core --no-default-features` — PASS
  - `cargo check -p rustrbo-hal --no-default-features` — PASS
  - `cargo clippy --workspace --all-targets -- -D warnings` — PASS (0 warnings)
  - `cargo test --workspace` — PASS (95 passed: 9 core, 6 config, 6 safety, 13 control, 7 estimation, 10 planning, 4 blackbox, 4 perception-ai, 15 hal, 4 telemetry, 7 bridge, 2 runtime unit, 8 SIL integration; 0 failed)
  - `cargo run -p rustrbo-runtime -- --help` — PASS
- Next milestone: **Milestone 18** (Hardware Bring-Up Guide, ARM64 Cross-Compile CI & Phase 2 Release Polish).

### Milestone 16 — Completed (2026-12-31)
- Added 12th workspace crate `crates/bridge` (`rustrbo-bridge`) enforcing zero-panic policy (`#![cfg_attr(not(test), deny(clippy::unwrap_used, clippy::expect_used, clippy::panic))]`) and flat dependency graph (depends only on `rustrbo-core`, `serde`, `serde_json`, `thiserror`):
  - `topics.rs`: canonical Zenoh / ROS 2 topic constants (`/rt/cmd_vel`, `/rt/odom`, `/rt/scan`, `/rt/imu`, `/rt/joint_states`, `/rt/safety/state`), `BridgeTopic` enum with ROS 2 type names, namespace-aware `key_expr`, and `parse_topic`.
  - `codec.rs`: ROS 2-compatible JSON primitives (`RosTime`, `RosHeader`, `RosVector3`, `RosPoint`, `RosQuaternion`, `RosEnvelope`), canonical 12-DOF quadruped joint names (`fl_hip`..`rr_calf`), lossless SI codecs for all 6 message types (`RosTwistMsg`, `RosOdometryMsg`, `RosLaserScanMsg`, `RosImuMsg`, `RosJointStateMsg`, `RosSafetyStateMsg`), finite/bounds/duplicate validation, and `encode_json`/`decode_json`.
  - `transport.rs`: `BridgeError`, `BridgeMessage`, `QueuePolicy`, `PubSubTransport` trait, in-process FIFO `LoopbackTransport`, `ZenohBridgeConfig`, feature-gated `ZenohTransport` hook (`--features zenoh`), and typed `BridgeNode<T>` facade.
- Registered `crates/bridge` in root `Cargo.toml` workspace members.
- Verification:
  - `cargo fmt --all -- --check` — PASS
  - `cargo check -p rustrbo-core --no-default-features` — PASS
  - `cargo check -p rustrbo-bridge --features zenoh` — PASS
  - `cargo clippy --workspace --all-targets -- -D warnings` — PASS (0 warnings)
  - `cargo clippy -p rustrbo-bridge --all-targets --features zenoh -- -D warnings` — PASS (0 warnings)
  - `cargo test --workspace` — PASS (89 passed: 9 core, 6 config, 6 safety, 13 control, 7 estimation, 10 planning, 4 blackbox, 4 perception-ai, 13 hal, 4 telemetry, 7 bridge, 2 runtime unit, 4 SIL integration; 0 failed)
  - `cargo test -p rustrbo-bridge --features zenoh` — PASS (8 passed, 0 failed)
- Next milestone: **Milestone 17** (Dynamic SIL Scenarios & Regression Suite).

### Milestone 15 — Completed (2026-12-31)
- Extended `crates/telemetry` (`rustrbo-telemetry`):
  - `server.rs`: added `lidar_xy`/`path_xy` (`#[serde(default)]`) to `TelemetrySnapshot`, `downsample_lidar_xy`, `OperatorCommand`/`OperatorMode`/`OperatorCommandReceiver`, `TelemetryState::with_commands` bounded queue, and REST endpoints `POST /api/estop`, `POST /api/reset`, `POST /api/mode`, `POST /api/teleop` (returning `202 Accepted`, `400` on non-finite teleop, `429 Too Many Requests` on full queue, `503` when disabled).
  - `dashboard.rs`: added HTML5 `<canvas id="map-canvas">` rendering grid, planned path polyline, LiDAR hit points, and robot pose heading arrow, plus E-STOP/RESET/AUTO/MANUAL/IDLE buttons and teleop pad.
- Wired live `lidar_xy` and `path_xy` into `TelemetryPublisher::publish` inside `crates/runtime/src/engine.rs`.
- Verification:
  - `cargo fmt --all -- --check` — PASS
  - `cargo check -p rustrbo-core --no-default-features` — PASS
  - `cargo clippy --workspace --all-targets -- -D warnings` — PASS (0 warnings)
  - `cargo test --workspace` — PASS (82 passed: 9 core, 6 config, 6 safety, 13 control, 7 estimation, 10 planning, 4 blackbox, 4 perception-ai, 13 hal, 4 telemetry, 2 runtime unit, 4 SIL integration; 0 failed)
- Next milestone: **Milestone 16** (`rustrbo-bridge` Zenoh / ROS 2 Interoperability Bridge).

### Milestone 14 — Completed (2026-12-31)
- Implemented `#![no_std]` zero-alloc `crates/control/src/quadruped_dynamics.rs`:
  - Raised-cosine zero-impact swing trajectory (`zero_impact_swing_z`, analytical `zero_impact_swing_vz`, cycloid `zero_impact_horizontal_blend`) guaranteeing zero lift-off and touchdown velocity (`z'(0) = z'(1) = 0`).
  - `BodyBalanceController` (IMU roll/pitch PD attitude stabilization with gyro damping and per-leg clamped height offsets matching `quadruped.rs` sign conventions).
  - `StairContactAdapter` tracking per-leg early touchdown (raised stair riser latch after swing midpoint) and late contact (controlled downward leg extension until floor contact), with smooth decay back to nominal on flat terrain.
- Verification:
  - `cargo fmt --all -- --check` — PASS
  - `cargo check -p rustrbo-core --no-default-features` — PASS
  - `cargo check -p rustrbo-control --no-default-features` — PASS
  - `cargo clippy --workspace --all-targets -- -D warnings` — PASS (0 warnings)
  - `cargo test --workspace` — PASS (80 passed: 9 core, 6 config, 6 safety, 13 control, 7 estimation, 10 planning, 4 blackbox, 4 perception-ai, 13 hal, 2 telemetry, 2 runtime unit, 4 SIL integration; 0 failed)
- Next milestone: **Milestone 15** (Interactive Telemetry Console & Operator Teleop API).

### Milestone 13 — Completed (2026-12-31)
- Implemented `crates/planning/src/mapper.rs` (`OccupancyMapper`, `MapperConfig`): incremental log-odds Bayesian 2D occupancy grid mapper using integer Bresenham raytracing, marking free corridor cells, occupied hit cells, keeping occluded cells `Unknown`, and exporting compact occupancy bytes (`0=free, 1=occupied, 2=unknown`).
- Implemented `#![no_std]` zero-alloc `crates/estimation/src/scan_matcher.rs` (`ScanMatcher`, `ScanMatchConfig`, `OccupancyMapView`): 2D correlative scan-to-map matcher with smooth 4-neighbor hit kernel and tie-breaking penalty; unit test proves `>= 80%` drift recovery on a synthetic room scan.
- Verification:
  - `cargo fmt --all -- --check` — PASS
  - `cargo check -p rustrbo-core --no-default-features` — PASS
  - `cargo check -p rustrbo-estimation --no-default-features` — PASS
  - `cargo clippy --workspace --all-targets -- -D warnings` — PASS (0 warnings)
  - `cargo test --workspace` — PASS (77 passed: 9 core, 6 config, 6 safety, 10 control, 7 estimation, 10 planning, 4 blackbox, 4 perception-ai, 13 hal, 2 telemetry, 2 runtime unit, 4 SIL integration; 0 failed)
- Next milestone: **Milestone 14** (Advanced Quadruped Dynamics).

### Milestone 12 — Completed (2026-12-31)
- Launched **Phase 2** roadmap (Milestones 12–18) in `ROADMAP.md`: real hardware codecs, 2D SLAM/scan-matching, whole-body quadruped balance, interactive `<canvas>` telemetry + teleop API, Zenoh/ROS 2 bridge crate, dynamic SIL suite, and ARM64 bring-up/release CI.
- Extended `#![no_std]` zero-alloc `crates/hal` (`rustrbo-hal`):
  - `lidar_codec.rs`: 47-byte LD19 packet codec with CRC-8 (`0x4D`), range/intensity filtering, and 360° degree-bin `Ld19ScanAssembler`.
  - `imu_codec.rs`: 11-byte WitMotion WT901 binary codec (`0x51` accel, `0x52` gyro, `0x53` RPY) with wrapping checksum and 3-packet `Wt901Assembler` emitting SI `ImuSample`.
  - `can_mit.rs`: added hardware-independent `CanBus` trait and fixed-capacity FIFO `LoopbackCanBus<N>`.
- Verification:
  - `cargo fmt --all -- --check` — PASS
  - `cargo check -p rustrbo-core --no-default-features` — PASS
  - `cargo check -p rustrbo-hal --no-default-features` — PASS
  - `cargo clippy --workspace --all-targets -- -D warnings` — PASS (0 warnings)
  - `cargo test --workspace` — PASS (75 passed: 9 core, 6 config, 6 safety, 10 control, 6 estimation, 9 planning, 4 blackbox, 4 perception-ai, 13 hal, 2 telemetry, 2 runtime unit, 4 SIL integration; 0 failed)
- Next milestone: **Milestone 13** (2D Bayesian Occupancy Mapping & Scan-to-Map Localization).

### Milestone 11 — Completed (2026-12-31)
- Added `repository.workspace = true` to all 11 member `Cargo.toml` manifests (eliminating all Cargo workspace warnings).
- Added `.github/workflows/ci.yml` automating `cargo fmt --check`, `no_std` verification for all 5 System 0 crates (`core`, `safety`, `control`, `estimation`, `hal`), `--features onnx` check, `clippy -D warnings`, and `cargo test --workspace`.
- Finalized `README.md` with Mermaid architecture diagram, full crate matrix, CLI quickstart commands, and Hardware BOM tables for both the wheeled DiffDrive MVP (~500–900 PLN) and the 12-DOF BLDC CAN stair-climbing quadruped (~6,000–12,000 PLN DIY / EDU).
- Ran `cargo fmt --all` and verified clean formatting across the entire workspace.
- Final Verification:
  - `cargo fmt --all -- --check` — PASS
  - `cargo check -p rustrbo-{core,safety,control,estimation,hal} --no-default-features` — PASS (all 5 `no_std` crates)
  - `cargo check -p rustrbo-perception-ai --features onnx` — PASS
  - `cargo clippy --workspace --all-targets -- -D warnings` — PASS (0 warnings)
  - `cargo test --workspace` — PASS (70 passed, 0 failed)
- Recurring 30-minute milestone cron stopped upon completion of all 11 milestones.

### Milestone 10 — Completed (2026-12-31)
- Implemented `crates/runtime` (`rustrbo-runtime` lib + `rustrbo` binary):
  - `cli.rs`: zero-dependency CLI parser supporting `--config`, `--sim-steps`, `--record`, `--replay`, `--telemetry`, and `--help`.
  - `engine.rs`: `RuntimeEngine` composing all 10 sibling crates (`config`, `safety`, `control`, `estimation`, `planning`, `perception-ai`, `blackbox`, `hal`, `telemetry`) with System 0 deterministic loop, 10 Hz throttled System 1 DWA planning, System 2 Behavior Tree tick, non-blocking perception/blackbox/telemetry hooks, `run_headless_sil`, and `replay_mcap`.
  - `main.rs`: zero-panic async Tokio entrypoint returning clean `ExitCode`.
- Added end-to-end headless SIL harness (`crates/runtime/tests/sil_harness.rs`):
  - `diffdrive_obstacle_avoidance_without_collision`
  - `lidar_dropout_triggers_safe_stop_and_halts_motion`
  - `quadruped_stair_climb_remains_stable_within_tilt_limits`
  - `mcap_record_and_replay_regression_captures_edge_cases`
- Verification:
  - `cargo check -p rustrbo-core --no-default-features` — PASS
  - `cargo clippy --workspace --all-targets -- -D warnings` — PASS (0 warnings)
  - `cargo test --workspace` — PASS (70 passed: 9 core, 6 config, 6 safety, 10 control, 6 estimation, 9 planning, 4 blackbox, 4 perception-ai, 8 hal, 2 telemetry, 2 runtime unit, 4 SIL integration; 0 failed)
  - `cargo run -p rustrbo-runtime -- --help` — PASS
- Next milestone: **Milestone 11** (OpenSource Release Prep).

### Milestone 9 — Completed (2026-12-31)
- Added `axum` (`0.8`, `ws` feature) and Tokio `net` feature to root workspace dependencies.
- Implemented `crates/telemetry` (`rustrbo-telemetry`):
  - `server.rs`: `TelemetrySnapshot`, `HealthResponse`, non-blocking `TelemetryPublisher` / `TelemetryState` (`tokio::sync::watch`), Axum router serving `/`, `/health` (`200 OK` / `503 SERVICE_UNAVAILABLE` on safe-stop), `/state` (JSON), and `/ws` (WebSocket fanout), plus `spawn_server` with graceful shutdown.
  - `dashboard.rs`: embedded single-page dark-mode HTML/JS live diagnostics dashboard with WebSocket auto-reconnect and `/state` initial fetch.
- Verification:
  - `cargo check -p rustrbo-core --no-default-features` — PASS
  - `cargo clippy --workspace --all-targets -- -D warnings` — PASS (0 warnings)
  - `cargo test --workspace` — PASS (64 passed: 9 core, 6 config, 6 safety, 10 control, 6 estimation, 9 planning, 4 blackbox, 4 perception-ai, 8 hal, 2 telemetry; 0 failed)
- Next milestone: **Milestone 10** (`rustrbo-runtime` + SIL integration tests).

### Milestone 8 — Completed (2026-12-31)
- Implemented `#![no_std]` zero-alloc `crates/hal` (`rustrbo-hal`):
  - `can_mit.rs`: 8-byte MIT/FOC BLDC CAN frame packing/unpacking (`pack_mit_command`, `unpack_mit_command`, `pack_mit_feedback`, `unpack_mit_feedback`, `MIT_ENABLE_MOTOR`/`DISABLE`/`ZERO`), plus `SocketCanDriver` timeout and reconnect backoff state machine.
  - `uart.rs`: fixed-capacity `UartFrame` (64-byte payload, XOR checksum, `WheelCommand` encoding) and `UartDriver` timeout/retry/reconnect state machine.
  - `mock.rs`: `MockHardware` SIL backend implementing `Actuator<Command = ActuatorOutput>` for both `DiffDrive` and `Quadruped` (with `ObstacleRect` 2D LiDAR raycasting, `set_lidar_enabled` dropout injection, `StairProfile` elevation/pitch, and `emergency_stop`).
- Verification:
  - `cargo check -p rustrbo-core --no-default-features` — PASS
  - `cargo check -p rustrbo-hal --no-default-features` — PASS
  - `cargo clippy --workspace --all-targets -- -D warnings` — PASS (0 warnings)
  - `cargo test --workspace` — PASS (62 passed: 9 core, 6 config, 6 safety, 10 control, 6 estimation, 9 planning, 4 blackbox, 4 perception-ai, 8 hal; 0 failed)
- Next milestone: **Milestone 9** (`rustrbo-telemetry`).

### Milestone 7 — Completed (2026-12-31)
- Implemented `crates/perception-ai` (`rustrbo-perception-ai`):
  - `pipeline.rs`: zero-copy `ImageFrame` (`Arc<[u8]>`), non-blocking 1-slot `drop_oldest_channel` (`DropOldestSender`/`DropOldestReceiver` counting dropped frames), `PerceptionConfig`, `PerceptionMode::AiActive` / `LidarOnlyFallback`, `PerceptionWorker` + `PerceptionHandle` with confidence filtering, edge-case uncertainty flag, staleness check, and consecutive-error fallback.
  - `backends.rs`: `MockInferenceEngine` (configurable latency/fault injection) and `OnnxInferenceEngine` / `OnnxEngineConfig` hook behind `--features onnx` (clean compilation without external `libonnxruntime` binaries in CI).
- Verification:
  - `cargo check -p rustrbo-core --no-default-features` — PASS
  - `cargo check -p rustrbo-perception-ai --features onnx` — PASS
  - `cargo clippy --workspace --all-targets -- -D warnings` — PASS (0 warnings)
  - `cargo test --workspace` — PASS (54 passed: 9 core, 6 config, 6 safety, 10 control, 6 estimation, 9 planning, 4 blackbox, 4 perception-ai; 0 failed)
- Next milestone: **Milestone 8** (`rustrbo-hal`).

### Milestone 6 — Completed (2026-12-31)
- Added `tokio` (`1`, async runtime/sync/macros/time/io-util/fs) to workspace dependencies.
- Implemented `crates/blackbox` (`rustrbo-blackbox`):
  - `records.rs`: `BlackboxRecord` envelope (`Imu`, `LaserScan`, `WheelOdometry`, `QuadrupedState`, `Pose`, `Command`, `Health`, `Battery`, `Perception`), `EdgeCaseReason`, `EdgeCaseTag`, and `EdgeCasePolicy` (auto-tagging uncertain AI detections and safety safe-stop interventions).
  - `mcap_wire.rs`: pure-Rust zero-panic MCAP v0 binary writer & reader validating leading/trailing `\x89MCAP0\r\n` magic, lazy `Channel` registration, monotonic per-channel sequence numbers, JSON message payloads, `edge_case` metadata records, and bounds-checked parsing.
  - `recorder.rs`: async Tokio `BlackboxRecorder` + non-blocking `BlackboxHandle` (`try_record` counting dropped messages when full) + deterministic `BlackboxReplayer` yielding `(record, dt_ns)`.
- Verification:
  - `cargo check -p rustrbo-core --no-default-features` — PASS
  - `cargo clippy --workspace --all-targets -- -D warnings` — PASS (0 warnings)
  - `cargo test --workspace` — PASS (50 passed: 9 core, 6 config, 6 safety, 10 control, 6 estimation, 9 planning, 4 blackbox; 0 failed)
- Next milestone: **Milestone 7** (`rustrbo-perception-ai`).

### Milestone 5 — Completed (2026-12-31)
- Implemented `crates/planning` (`rustrbo-planning`) covering System 1 & System 2:
  - `grid.rs`: `OccupancyGrid` with world↔grid transforms, elevation layer, `StepFeasibilityConfig` / `TerrainTransition` (quadruped climbable stairs vs wheeled blocked), exact cell-surface `nearest_obstacle_distance`, and exact cell-surface `inflated` map builder.
  - `astar.rs`: 8-connected `AStarPlanner` with octile heuristic, diagonal corner-cut prevention, and stair-step cost/feasibility filtering.
  - `dwa.rs`: `DwaPlanner` with acceleration-bounded dynamic window, cell occupancy + surface clearance collision rejection, saturating clearance score, and combined heading + goal-progress scoring. Verified with closed-loop A* + DWA obstacle avoidance.
  - `behavior_tree.rs`: System 2 Behavior Tree skeleton (`NodeStatus`, `BehaviorNode`, `Sequence`, `Selector`, `Condition`, `Action`, `MissionContext`, `build_default_mission_tree`).
- Verification:
  - `cargo check -p rustrbo-core --no-default-features` — PASS
  - `cargo clippy --workspace --all-targets -- -D warnings` — PASS (0 warnings)
  - `cargo test --workspace` — PASS (46 passed: 9 core, 6 config, 6 safety, 10 control, 6 estimation, 9 planning; 0 failed)
- Next milestone: **Milestone 6** (`rustrbo-blackbox`).

### Milestone 4 — Completed (2026-12-31)
- Implemented `#![no_std]` zero-alloc `crates/estimation` (`rustrbo-estimation`):
  - `odometry.rs`: `WheelOdometryIntegrator` (RK2 midpoint integration with `track_width` validation) and `LeggedOdometryIntegrator` (3-DOF FK contact-based body displacement and height estimation matching `rustrbo-control` joint conventions, ignoring swing legs).
  - `ekf.rs`: stack-allocated 5-state `PlanarEkf` (`[px, py, theta, v, omega]`) with sequential scalar Kalman updates (no matrix inversion), angle wraparound normalization across `±π`, enforced covariance symmetry/positive diagonal, and `StateEstimator` impl returning `Pose3D`.
- Verification:
  - `cargo check -p rustrbo-core --no-default-features` — PASS
  - `cargo check -p rustrbo-estimation --no-default-features` — PASS
  - `cargo clippy --workspace --all-targets -- -D warnings` — PASS (0 warnings)
  - `cargo test --workspace` — PASS (37 passed: 9 core, 6 config, 6 safety, 10 control, 6 estimation; 0 failed)
- Next milestone: **Milestone 5** (`rustrbo-planning`).

### Milestone 3 — Completed (2026-12-31)
- Implemented `#![no_std]` zero-alloc `crates/control` (`rustrbo-control`):
  - `pid.rs`: `PidController` with symmetric integral clamping anti-windup, output saturation, and `SlewRateLimiter`.
  - `diff_drive.rs`: `DiffDriveKinematics` (forward/inverse kinematics with curvature-preserving proportional desaturation) and `DiffDriveController` (`LocomotionController` + closed-loop PID feedback variant).
  - `quadruped.rs`: exact analytical 3-DOF `solve_leg_ik` / `solve_leg_fk` for all 4 legs, `QuadrupedController` supporting `Stand`, `Trot` (diagonal pairs), `Crawl` (4-beat), and `StairClimb` (elevated step clearance + body-pitch adaptation), emitting 12 MIT/FOC `JointCommand` frames with gravity feedforward torque estimates.
- Verification:
  - `cargo check -p rustrbo-core --no-default-features` — PASS
  - `cargo check -p rustrbo-control --no-default-features` — PASS
  - `cargo clippy --workspace --all-targets -- -D warnings` — PASS (0 warnings)
  - `cargo test --workspace` — PASS (31 passed: 9 core, 6 config, 6 safety, 10 control; 0 failed)
- Next milestone: **Milestone 4** (`rustrbo-estimation`).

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
