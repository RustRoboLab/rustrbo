# RustRbo Hardware Bring-Up Guide (15-Minute Deployment)

This guide takes you from a fresh Linux ARM64 SBC (**Raspberry Pi 5** or **NVIDIA Jetson Orin Nano**) to running the single-binary `rustrbo` runtime with real sensors, deterministic device symlinks, live `<canvas>` telemetry, and a mandatory safety pre-flight checklist.

---

## 1. Binary Deployment & Cross-Compilation

### Option A: Prebuilt Release Tarball (Recommended)

Download the matching tarball from GitHub Releases (`x86_64-unknown-linux-gnu` or `aarch64-unknown-linux-gnu`), verify its SHA-256 checksum, and install:

```bash
sha256sum -c rustrbo-v0.2.0-aarch64-unknown-linux-gnu.tar.gz.sha256
tar -xzf rustrbo-v0.2.0-aarch64-unknown-linux-gnu.tar.gz

sudo install -m 0755 rustrbo /usr/local/bin/rustrbo
sudo mkdir -p /etc/rustrbo /var/log/rustrbo
sudo cp configs/robot_sim_diffdrive.toml /etc/rustrbo/robot.toml
```

### Option B: Local Cross-Compile for ARM64 (`aarch64-unknown-linux-gnu`)

On an x86_64 Ubuntu/Debian host:

```bash
rustup target add aarch64-unknown-linux-gnu
sudo apt-get update && sudo apt-get install -y gcc-aarch64-linux-gnu

CARGO_TARGET_AARCH64_UNKNOWN_LINUX_GNU_LINKER=aarch64-linux-gnu-gcc \
  cargo build --release --locked --target aarch64-unknown-linux-gnu -p rustrbo-runtime
```

The single deployable binary is produced at `target/aarch64-unknown-linux-gnu/release/rustrbo`.

---

## 2. Deterministic Device Symlinks (`udev` Rules)

USB-serial numbering (`/dev/ttyUSB0`, `/dev/ttyUSB1`) changes across reboots. Create `/etc/udev/rules.d/99-rustrbo.rules`:

```udev
# LD19 2D LiDAR (Silicon Labs CP2102)
SUBSYSTEM=="tty", ATTRS{idVendor}=="10c4", ATTRS{idProduct}=="ea60", MODE="0660", GROUP="dialout", SYMLINK+="rustrbo-lidar"

# WitMotion WT901 9-Axis IMU (WCH CH340)
SUBSYSTEM=="tty", ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="7523", MODE="0660", GROUP="dialout", SYMLINK+="rustrbo-imu"

# ESP32 UART Motor/Encoder Bridge (adjust idVendor/idProduct or add ATTRS{serial} if sharing CP2102/CH340)
SUBSYSTEM=="tty", ATTRS{idVendor}=="303a", ATTRS{idProduct}=="1001", MODE="0660", GROUP="dialout", SYMLINK+="rustrbo-mcu"
```

> **Tip**: If two adapters share the same USB bridge chip (e.g., two CP2102s), check each device's unique serial with `udevadm info -a -n /dev/ttyUSB0 | grep '{serial}'` and add `ATTRS{serial}=="<id>"`.

Grant serial permissions and reload rules:

```bash
sudo usermod -aG dialout "$USER"
sudo udevadm control --reload-rules
sudo udevadm trigger
ls -l /dev/rustrbo-*
```

---

## 3. Sensor & Actuator Bus Setup

### LD19 2D LiDAR (`/dev/rustrbo-lidar`)
- **Baud rate**: `230400`, 8N1
- **Wire protocol**: 47-byte packets starting with header `0x54 0x2C`, verified by CRC-8 (polynomial `0x4D`), assembled into full 360° scans by `rustrbo_hal::lidar_codec::Ld19ScanAssembler`.
- **Sanity check**: `stty -F /dev/rustrbo-lidar 230400 raw -echo && xxd -l 94 /dev/rustrbo-lidar` (look for recurring `542c`).

### WitMotion WT901 9-Axis IMU (`/dev/rustrbo-imu`)
- **Baud rate**: `115200` (or `9600` factory default — configure to `115200` for 100 Hz output)
- **Wire protocol**: 11-byte packets starting with `0x55` (`0x51` accel, `0x52` gyro, `0x53` RPY Euler angles) with wrapping checksum, fused into SI `ImuSample` frames by `rustrbo_hal::imu_codec::Wt901Assembler`.
- **Mounting**: Verify body-frame orientation (`+X` forward, `+Y` left, `+Z` up) matches `[extrinsics.imu_offset]` in `/etc/rustrbo/robot.toml`.

### DiffDrive ESP32 UART Bridge (`/dev/rustrbo-mcu`)
- **Protocol**: Fixed-capacity 64-byte framed codec with XOR checksum (`rustrbo_hal::uart::UartFrame`), encoding wheel velocity commands (`WheelCommand`) with timeout/retry/reconnect FSM (`UartDriver`).
- **Safety requirement**: Always enable a hardware watchdog on the ESP32 (~150–250 ms) that cuts motor PWM independently if UART heartbeats stop.

### Quadruped 12-DOF BLDC SocketCAN (`can0`)
Install `can-utils` and bring up `can0` at 1 Mbps:

```bash
sudo apt-get install -y can-utils
sudo ip link set can0 type can bitrate 1000000 restart-ms 100
sudo ip link set can0 up
candump can0
```

For persistent bring-up across reboots using `systemd-networkd`, create `/etc/systemd/network/80-can.network`:

```ini
[Match]
Name=can0

[CAN]
BitRate=1M
RestartSec=100ms
```

Enable it with `sudo systemctl enable --now systemd-networkd`.

**Canonical MIT/FOC Motor ID Table** (8-byte frames in `rustrbo_hal::can_mit`, matching `rustrbo_core::locomotion::JointId` and `rustrbo_bridge::codec`):

| Motor Index | Joint Name (`ROS 2 / Zenoh`) | Leg | Role |
| :---: | :--- | :--- | :--- |
| `0` | `fl_hip` | FrontLeft | HipAbduction |
| `1` | `fl_thigh` | FrontLeft | Thigh |
| `2` | `fl_calf` | FrontLeft | Calf |
| `3` | `fr_hip` | FrontRight | HipAbduction |
| `4` | `fr_thigh` | FrontRight | Thigh |
| `5` | `fr_calf` | FrontRight | Calf |
| `6` | `rl_hip` | RearLeft | HipAbduction |
| `7` | `rl_thigh` | RearLeft | Thigh |
| `8` | `rl_calf` | RearLeft | Calf |
| `9` | `rr_hip` | RearRight | HipAbduction |
| `10` | `rr_thigh` | RearRight | Thigh |
| `11` | `rr_calf` | RearRight | Calf |

---

## 4. Production `systemd` Service

Create `/etc/systemd/system/rustrbo.service`:

```ini
[Unit]
Description=RustRbo Autonomy Runtime
After=network-online.target systemd-networkd.service
Wants=network-online.target

[Service]
Type=simple
User=rustrbo
SupplementaryGroups=dialout
ExecStart=/usr/local/bin/rustrbo --config /etc/rustrbo/robot.toml --record /var/log/rustrbo/session.mcap --telemetry
Restart=on-failure
RestartSec=2
LimitMEMLOCK=infinity
NoNewPrivileges=true

[Install]
WantedBy=multi-user.target
```

Enable and monitor logs:

```bash
sudo useradd -r -s /usr/sbin/nologin -G dialout rustrbo || true
sudo chown -R rustrbo:rustrbo /var/log/rustrbo
sudo systemctl daemon-reload
sudo systemctl enable --now rustrbo
journalctl -u rustrbo -f
```

---

## 5. Live Telemetry Console & Zenoh / ROS 2 Bridge

When `--telemetry` is active (default bind `127.0.0.1:8080`, override `telemetry_bind` in `/etc/rustrbo/robot.toml` to `0.0.0.0:8080` on a trusted LAN):

- Open **`http://<robot-ip>:8080/`** for the embedded HTML5 `<canvas>` dashboard (live LiDAR scan points, planned path polyline, robot heading arrow, FSM state, battery, and operator controls).
- **Diagnostics endpoints**: `GET /health` (`200 OK` / `503 Service Unavailable` when halted), `GET /state` (JSON `TelemetrySnapshot`), `WS /ws` (live stream).
- **Operator REST control**:
  ```bash
  curl -X POST http://<robot-ip>:8080/api/estop
  curl -X POST http://<robot-ip>:8080/api/reset
  curl -X POST -H 'Content-Type: application/json' -d '{"mode":"Idle"}' http://<robot-ip>:8080/api/mode
  curl -X POST -H 'Content-Type: application/json' -d '{"linear_x":0.2,"linear_y":0.0,"angular_z":0.0}' http://<robot-ip>:8080/api/teleop
  ```
- **Zenoh / ROS 2 canonical topics** (`rustrbo-bridge`): `/rt/cmd_vel`, `/rt/odom`, `/rt/scan`, `/rt/imu`, `/rt/joint_states`, `/rt/safety/state`.

---

## 6. Mandatory Safety Pre-Flight Checklist

Complete **every** item before letting the robot touch the ground:

- [ ] **Hardware E-STOP**: Physical latching emergency-stop switch wired directly in series with motor power (independent of software and Linux).
- [ ] **Test Stand Elevation**: First power-on performed with wheels off the floor / quadruped suspended in a gantry harness.
- [ ] **LiDAR Dropout Fault Test**: Disconnect `/dev/rustrbo-lidar` while running — verify `SafetyState::Fault` (`SensorTimeout`) triggers within `lidar_timeout_ms`, actuators stop immediately, and `GET /health` returns HTTP `503`.
- [ ] **Operator REST E-STOP Test**: Send `POST /api/estop` — verify immediate transition to `SafetyState::EmergencyStop` and zero torque/velocity output.
- [ ] **Battery Cutoff Verification**: Confirm `min_battery_voltage` and `max_battery_current` in `/etc/rustrbo/robot.toml` match your LiPo chemistry and BMS limits.
- [ ] **IMU Roll/Pitch Sign Check**: Tilt robot nose-down and left-side-down while observing `/state` — confirm signs match the body frame before enabling `BodyBalanceController`.
- [ ] **Quadruped Zero Calibration**: Verify all 12 BLDC actuators (`fl_hip`..`rr_calf`) report `0.0 rad` at the calibrated zero pose and match `MIT_ZERO_POSITION` limits before commanding `Trot` or `StairClimb`.
- [ ] **MCAP Blackbox Writable**: Verify `/var/log/rustrbo/session.mcap` grows during a test run and passes `rustrbo --replay /var/log/rustrbo/session.mcap`.
