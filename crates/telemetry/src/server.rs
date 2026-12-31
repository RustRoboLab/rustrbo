//! Axum HTTP/WebSocket telemetry server backed by a `tokio::sync::watch` fanout
//! and bounded operator command queue.

use std::net::SocketAddr;
use std::time::Instant;

use axum::Router;
use axum::extract::State;
use axum::extract::ws::{Message, WebSocket, WebSocketUpgrade};
use axum::http::StatusCode;
use axum::response::{Html, IntoResponse, Json, Response};
use axum::routing::{get, post};
use rustrbo_core::geometry::{Pose3D, Twist};
use rustrbo_core::locomotion::LocomotionMode;
use rustrbo_core::safety::{FaultKind, HealthStatus, SafetyState};
use rustrbo_core::sensors::{BatteryState, LaserScan};
use rustrbo_core::units::{Meters, MetersPerSecond, RadiansPerSecond, TimestampNs};
use serde::{Deserialize, Serialize};
use tokio::net::TcpListener;
use tokio::sync::{mpsc, oneshot, watch};
use tokio::task::JoinHandle;

use crate::TelemetryError;
use crate::dashboard::DASHBOARD_HTML;

/// Serializable live snapshot published by the runtime to operators.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct TelemetrySnapshot {
    pub robot_name: String,
    pub mode: LocomotionMode,
    pub timestamp: TimestampNs,
    pub health: HealthStatus,
    pub pose: Pose3D,
    pub twist: Twist,
    pub battery: Option<BatteryState>,
    pub min_obstacle_distance: Option<Meters>,
    pub perception_active: bool,
    pub tick_count: u64,
    #[serde(default)]
    pub lidar_xy: Vec<[f32; 2]>,
    #[serde(default)]
    pub path_xy: Vec<[f32; 2]>,
}

impl TelemetrySnapshot {
    pub fn initial(robot_name: impl Into<String>, mode: LocomotionMode) -> Self {
        Self {
            robot_name: robot_name.into(),
            mode,
            timestamp: TimestampNs::ZERO,
            health: HealthStatus::new(SafetyState::Init, None, TimestampNs::ZERO),
            pose: Pose3D::default(),
            twist: Twist::ZERO,
            battery: None,
            min_obstacle_distance: None,
            perception_active: false,
            tick_count: 0,
            lidar_xy: Vec::new(),
            path_xy: Vec::new(),
        }
    }
}

/// Projects and downsamples valid `LaserScan` hit points into world-frame `[x, y]` coordinates.
pub fn downsample_lidar_xy(pose: Pose3D, scan: &LaserScan, max_points: usize) -> Vec<[f32; 2]> {
    let ranges = scan.ranges();
    if ranges.is_empty() || max_points == 0 {
        return Vec::new();
    }
    let stride = (ranges.len() / max_points).max(1);
    let min_r = scan.range_min.as_f64();
    let max_r = scan.range_max.as_f64();
    let yaw = pose.orientation.yaw.as_f64();
    let mut pts = Vec::with_capacity(max_points.min(ranges.len()));

    for (i, &r_f32) in ranges.iter().enumerate().step_by(stride) {
        let r = f64::from(r_f32);
        if !r.is_finite() || r < min_r || r >= max_r - 1e-3 {
            continue;
        }
        if let Some(a) = scan.angle_at(i) {
            let ang = yaw + a.as_f64();
            let wx = pose.position.x + r * ang.cos();
            let wy = pose.position.y + r * ang.sin();
            pts.push([wx as f32, wy as f32]);
        }
    }
    pts
}

/// JSON payload returned by `GET /health`.
#[derive(Copy, Clone, Debug, Eq, PartialEq, Serialize, Deserialize)]
pub struct HealthResponse {
    pub status: HealthLabel,
    pub safety_state: SafetyState,
    pub active_fault: Option<FaultKind>,
    pub uptime_ms: u64,
}

#[derive(Copy, Clone, Debug, Eq, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum HealthLabel {
    Ok,
    Degraded,
}

/// High-level operating mode requested via `POST /api/mode`.
#[derive(Copy, Clone, Debug, Eq, PartialEq, Hash, Serialize, Deserialize)]
pub enum OperatorMode {
    Idle,
    Autonomous,
    ManualOverride,
}

/// Request body for `POST /api/mode`.
#[derive(Copy, Clone, Debug, Eq, PartialEq, Serialize, Deserialize)]
pub struct ModeRequest {
    pub mode: OperatorMode,
}

/// Request body for `POST /api/teleop`.
#[derive(Copy, Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct TeleopRequest {
    pub linear_x: f64,
    pub linear_y: f64,
    pub angular_z: f64,
}

/// Operator command emitted by REST control endpoints toward System 0.
#[derive(Copy, Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum OperatorCommand {
    EmergencyStop,
    ResetSafety,
    SetMode(OperatorMode),
    Teleop(Twist),
}

/// Acknowledgement JSON returned by operator POST endpoints.
#[derive(Copy, Clone, Debug, Eq, PartialEq, Serialize, Deserialize)]
pub struct CommandAck {
    pub accepted: bool,
    pub command: &'static str,
}

/// Non-blocking receiver polled by the runtime loop for incoming operator commands.
pub struct OperatorCommandReceiver {
    rx: mpsc::Receiver<OperatorCommand>,
}

impl OperatorCommandReceiver {
    /// Pops the next queued operator command without blocking.
    pub fn try_recv(&mut self) -> Option<OperatorCommand> {
        self.rx.try_recv().ok()
    }
}

/// Non-blocking publisher feeding snapshots to all connected telemetry clients.
#[derive(Clone)]
pub struct TelemetryPublisher {
    tx: watch::Sender<TelemetrySnapshot>,
}

impl TelemetryPublisher {
    /// Replaces the latest snapshot without blocking the caller.
    pub fn publish(&self, snapshot: TelemetrySnapshot) {
        let _ = self.tx.send(snapshot);
    }

    /// Returns a clone of the most recently published snapshot.
    pub fn current(&self) -> TelemetrySnapshot {
        self.tx.borrow().clone()
    }
}

/// Shared Axum router state.
#[derive(Clone)]
pub struct TelemetryState {
    rx: watch::Receiver<TelemetrySnapshot>,
    cmd_tx: Option<mpsc::Sender<OperatorCommand>>,
    started_at: Instant,
}

impl TelemetryState {
    /// Creates a read-only `(TelemetryPublisher, TelemetryState)` pair.
    pub fn channel(initial: TelemetrySnapshot) -> (TelemetryPublisher, Self) {
        let (tx, rx) = watch::channel(initial);
        (
            TelemetryPublisher { tx },
            Self {
                rx,
                cmd_tx: None,
                started_at: Instant::now(),
            },
        )
    }

    /// Creates a `(TelemetryPublisher, OperatorCommandReceiver, TelemetryState)` tuple
    /// enabling the operator control REST API with a bounded queue of `queue_capacity`.
    pub fn with_commands(
        initial: TelemetrySnapshot,
        queue_capacity: usize,
    ) -> (TelemetryPublisher, OperatorCommandReceiver, Self) {
        let (tx, rx) = watch::channel(initial);
        let (cmd_tx, cmd_rx) = mpsc::channel(queue_capacity.max(1));
        (
            TelemetryPublisher { tx },
            OperatorCommandReceiver { rx: cmd_rx },
            Self {
                rx,
                cmd_tx: Some(cmd_tx),
                started_at: Instant::now(),
            },
        )
    }

    pub fn uptime_ms(&self) -> u64 {
        self.started_at.elapsed().as_millis().min(u64::MAX as u128) as u64
    }

    fn enqueue_command(&self, cmd: OperatorCommand, label: &'static str) -> Response {
        let Some(tx) = &self.cmd_tx else {
            return (
                StatusCode::SERVICE_UNAVAILABLE,
                Json(CommandAck {
                    accepted: false,
                    command: label,
                }),
            )
                .into_response();
        };

        match tx.try_send(cmd) {
            Ok(()) => (
                StatusCode::ACCEPTED,
                Json(CommandAck {
                    accepted: true,
                    command: label,
                }),
            )
                .into_response(),
            Err(mpsc::error::TrySendError::Full(_)) => (
                StatusCode::TOO_MANY_REQUESTS,
                Json(CommandAck {
                    accepted: false,
                    command: label,
                }),
            )
                .into_response(),
            Err(mpsc::error::TrySendError::Closed(_)) => (
                StatusCode::SERVICE_UNAVAILABLE,
                Json(CommandAck {
                    accepted: false,
                    command: label,
                }),
            )
                .into_response(),
        }
    }
}

/// Builds the Axum `Router` exposing `/`, `/health`, `/state`, `/ws`, and `/api/*`.
pub fn build_router(state: TelemetryState) -> Router {
    Router::new()
        .route("/", get(dashboard_handler))
        .route("/health", get(health_handler))
        .route("/state", get(state_handler))
        .route("/ws", get(ws_handler))
        .route("/api/estop", post(estop_handler))
        .route("/api/reset", post(reset_handler))
        .route("/api/mode", post(mode_handler))
        .route("/api/teleop", post(teleop_handler))
        .with_state(state)
}

async fn dashboard_handler() -> Html<&'static str> {
    Html(DASHBOARD_HTML)
}

async fn health_handler(State(state): State<TelemetryState>) -> Response {
    let snap = state.rx.borrow().clone();
    let is_stop = snap.health.state.is_safe_stop();
    let body = HealthResponse {
        status: if is_stop {
            HealthLabel::Degraded
        } else {
            HealthLabel::Ok
        },
        safety_state: snap.health.state,
        active_fault: snap.health.active_fault,
        uptime_ms: state.uptime_ms(),
    };
    let code = if is_stop {
        StatusCode::SERVICE_UNAVAILABLE
    } else {
        StatusCode::OK
    };
    (code, Json(body)).into_response()
}

async fn state_handler(State(state): State<TelemetryState>) -> Json<TelemetrySnapshot> {
    Json(state.rx.borrow().clone())
}

async fn estop_handler(State(state): State<TelemetryState>) -> Response {
    state.enqueue_command(OperatorCommand::EmergencyStop, "estop")
}

async fn reset_handler(State(state): State<TelemetryState>) -> Response {
    state.enqueue_command(OperatorCommand::ResetSafety, "reset")
}

async fn mode_handler(
    State(state): State<TelemetryState>,
    Json(req): Json<ModeRequest>,
) -> Response {
    state.enqueue_command(OperatorCommand::SetMode(req.mode), "mode")
}

async fn teleop_handler(
    State(state): State<TelemetryState>,
    Json(req): Json<TeleopRequest>,
) -> Response {
    if !req.linear_x.is_finite() || !req.linear_y.is_finite() || !req.angular_z.is_finite() {
        return (
            StatusCode::BAD_REQUEST,
            Json(CommandAck {
                accepted: false,
                command: "teleop",
            }),
        )
            .into_response();
    }
    let twist = Twist::new(
        MetersPerSecond::new(req.linear_x),
        MetersPerSecond::new(req.linear_y),
        RadiansPerSecond::new(req.angular_z),
    );
    state.enqueue_command(OperatorCommand::Teleop(twist), "teleop")
}

async fn ws_handler(ws: WebSocketUpgrade, State(state): State<TelemetryState>) -> Response {
    let rx = state.rx.clone();
    ws.on_upgrade(move |socket| handle_ws_client(socket, rx))
}

async fn handle_ws_client(mut socket: WebSocket, mut rx: watch::Receiver<TelemetrySnapshot>) {
    let initial = rx.borrow().clone();
    if let Ok(text) = serde_json::to_string(&initial)
        && socket.send(Message::Text(text.into())).await.is_err()
    {
        return;
    }

    loop {
        if rx.changed().await.is_err() {
            break;
        }
        let next = rx.borrow_and_update().clone();
        match serde_json::to_string(&next) {
            Ok(text) => {
                if socket.send(Message::Text(text.into())).await.is_err() {
                    break;
                }
            }
            Err(_) => break,
        }
    }
}

/// Handle to a background telemetry HTTP/WebSocket server task.
pub struct RunningTelemetryServer {
    local_addr: SocketAddr,
    shutdown_tx: Option<oneshot::Sender<()>>,
    task: JoinHandle<Result<(), TelemetryError>>,
}

impl RunningTelemetryServer {
    #[inline]
    pub const fn local_addr(&self) -> SocketAddr {
        self.local_addr
    }

    /// Gracefully stops the server and waits for the background task to exit.
    pub async fn shutdown(mut self) -> Result<(), TelemetryError> {
        if let Some(tx) = self.shutdown_tx.take() {
            let _ = tx.send(());
        }
        match self.task.await {
            Ok(res) => res,
            Err(_) => Ok(()),
        }
    }
}

/// Binds `bind_addr` (e.g. `"127.0.0.1:8080"` or `"127.0.0.1:0"`) and spawns the Axum server.
pub async fn spawn_server(
    bind_addr: &str,
    state: TelemetryState,
) -> Result<RunningTelemetryServer, TelemetryError> {
    let addr: SocketAddr = bind_addr.parse().map_err(|e: std::net::AddrParseError| {
        TelemetryError::InvalidAddress {
            addr: bind_addr.to_string(),
            reason: e.to_string(),
        }
    })?;
    let listener = TcpListener::bind(addr).await?;
    let local_addr = listener.local_addr()?;
    let router = build_router(state);
    let (shutdown_tx, shutdown_rx) = oneshot::channel::<()>();

    let task = tokio::spawn(async move {
        axum::serve(listener, router)
            .with_graceful_shutdown(async {
                let _ = shutdown_rx.await;
            })
            .await
            .map_err(TelemetryError::Bind)
    });

    Ok(RunningTelemetryServer {
        local_addr,
        shutdown_tx: Some(shutdown_tx),
        task,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use rustrbo_core::units::Radians;
    use tokio::io::{AsyncReadExt, AsyncWriteExt};
    use tokio::net::TcpStream;

    async fn http_req(addr: SocketAddr, method: &str, path: &str, body: &str) -> (u16, String) {
        let mut stream = TcpStream::connect(addr).await.expect("connect");
        let req = format!(
            "{method} {path} HTTP/1.1\r\nHost: {addr}\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{body}",
            body.len()
        );
        stream.write_all(req.as_bytes()).await.expect("write");
        let mut resp = String::new();
        stream.read_to_string(&mut resp).await.expect("read");
        let (head, resp_body) = resp.split_once("\r\n\r\n").expect("http split");
        let status_line = head.lines().next().expect("status line");
        let code: u16 = status_line
            .split_whitespace()
            .nth(1)
            .expect("status code")
            .parse()
            .expect("u16");
        (code, resp_body.to_string())
    }

    #[tokio::test]
    async fn health_state_and_dashboard_endpoints() {
        let initial = TelemetrySnapshot::initial("rustrbo-test", LocomotionMode::Quadruped);
        let (publisher, state) = TelemetryState::channel(initial);
        let server = spawn_server("127.0.0.1:0", state).await.expect("spawn");
        let addr = server.local_addr();

        let (code, body) = http_req(addr, "GET", "/health", "").await;
        assert_eq!(code, 200);
        let health: HealthResponse = serde_json::from_str(&body).expect("json health");
        assert_eq!(health.status, HealthLabel::Ok);
        assert_eq!(health.safety_state, SafetyState::Init);

        let mut next = publisher.current();
        next.health =
            HealthStatus::new(SafetyState::Autonomous, None, TimestampNs::from_millis(500));
        next.tick_count = 42;
        next.perception_active = true;
        next.lidar_xy = vec![[1.0, 0.5], [1.5, -0.2]];
        next.path_xy = vec![[0.0, 0.0], [1.0, 0.5], [2.0, 0.0]];
        publisher.publish(next.clone());

        let (code, state_body) = http_req(addr, "GET", "/state", "").await;
        assert_eq!(code, 200);
        let decoded: TelemetrySnapshot = serde_json::from_str(&state_body).expect("json state");
        assert_eq!(decoded, next);

        let mut estop = publisher.current();
        estop.health = HealthStatus::new(
            SafetyState::EmergencyStop,
            Some(FaultKind::CollisionImminent),
            TimestampNs::from_millis(600),
        );
        publisher.publish(estop);
        let (code, health_body) = http_req(addr, "GET", "/health", "").await;
        assert_eq!(code, 503);
        let bad_health: HealthResponse = serde_json::from_str(&health_body).expect("json");
        assert_eq!(bad_health.status, HealthLabel::Degraded);

        let (code, html) = http_req(addr, "GET", "/", "").await;
        assert_eq!(code, 200);
        assert!(html.contains("<canvas id=\"map-canvas\""));
        assert!(html.contains("/api/estop"));

        server.shutdown().await.expect("shutdown");
    }

    #[tokio::test]
    async fn operator_rest_endpoints_enqueue_commands_and_backpressure() {
        let initial = TelemetrySnapshot::initial("rustrbo-op", LocomotionMode::Wheeled);
        let (_pub, mut cmd_rx, state) = TelemetryState::with_commands(initial, 3);
        let server = spawn_server("127.0.0.1:0", state).await.expect("spawn");
        let addr = server.local_addr();

        let (c1, _) = http_req(addr, "POST", "/api/estop", "{}").await;
        assert_eq!(c1, 202);
        let (c2, _) = http_req(addr, "POST", "/api/mode", r#"{"mode":"ManualOverride"}"#).await;
        assert_eq!(c2, 202);
        let (c3, _) = http_req(
            addr,
            "POST",
            "/api/teleop",
            r#"{"linear_x":0.4,"linear_y":0.0,"angular_z":-0.5}"#,
        )
        .await;
        assert_eq!(c3, 202);

        // Queue capacity = 3 -> fourth command returns 429 Too Many Requests.
        let (c4, _) = http_req(addr, "POST", "/api/reset", "{}").await;
        assert_eq!(c4, 429);

        assert_eq!(cmd_rx.try_recv(), Some(OperatorCommand::EmergencyStop));
        assert_eq!(
            cmd_rx.try_recv(),
            Some(OperatorCommand::SetMode(OperatorMode::ManualOverride))
        );
        assert_eq!(
            cmd_rx.try_recv(),
            Some(OperatorCommand::Teleop(Twist::new(
                MetersPerSecond::new(0.4),
                MetersPerSecond::new(0.0),
                RadiansPerSecond::new(-0.5),
            )))
        );

        let (c5, _) = http_req(addr, "POST", "/api/reset", "{}").await;
        assert_eq!(c5, 202);
        assert_eq!(cmd_rx.try_recv(), Some(OperatorCommand::ResetSafety));

        server.shutdown().await.expect("shutdown");
    }

    #[test]
    fn downsample_lidar_xy_projects_valid_rays() {
        let mut scan = LaserScan::new(
            TimestampNs::from_millis(10),
            Radians::new(0.0),
            Radians::new(0.5),
            Meters::new(0.1),
            Meters::new(10.0),
        );
        scan.push_range(2.0);
        scan.push_range(12.0); // beyond range_max -> ignored
        scan.push_range(1.5);
        let pts = downsample_lidar_xy(Pose3D::default(), &scan, 32);
        assert_eq!(pts.len(), 2);
        assert!((pts[0][0] - 2.0).abs() < 1e-4);
        assert!(pts[0][1].abs() < 1e-4);
    }

    #[tokio::test]
    async fn invalid_bind_address_returns_error() {
        let (_, state) =
            TelemetryState::channel(TelemetrySnapshot::initial("bad", LocomotionMode::Wheeled));
        let res = spawn_server("not-an-addr", state).await;
        assert!(matches!(res, Err(TelemetryError::InvalidAddress { .. })));
    }
}
