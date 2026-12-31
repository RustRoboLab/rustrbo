//! Axum HTTP/WebSocket telemetry server backed by a `tokio::sync::watch` fanout.

use std::net::SocketAddr;
use std::time::Instant;

use axum::extract::State;
use axum::extract::ws::{Message, WebSocket, WebSocketUpgrade};
use axum::http::StatusCode;
use axum::response::{Html, IntoResponse, Json, Response};
use axum::routing::get;
use axum::Router;
use rustrbo_core::geometry::{Pose3D, Twist};
use rustrbo_core::locomotion::LocomotionMode;
use rustrbo_core::safety::{FaultKind, HealthStatus, SafetyState};
use rustrbo_core::sensors::BatteryState;
use rustrbo_core::units::{Meters, TimestampNs};
use serde::{Deserialize, Serialize};
use tokio::net::TcpListener;
use tokio::sync::{oneshot, watch};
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
        }
    }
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
    started_at: Instant,
}

impl TelemetryState {
    /// Creates a linked `(TelemetryPublisher, TelemetryState)` pair.
    pub fn channel(initial: TelemetrySnapshot) -> (TelemetryPublisher, Self) {
        let (tx, rx) = watch::channel(initial);
        (
            TelemetryPublisher { tx },
            Self {
                rx,
                started_at: Instant::now(),
            },
        )
    }

    pub fn uptime_ms(&self) -> u64 {
        self.started_at.elapsed().as_millis().min(u64::MAX as u128) as u64
    }
}

/// Builds the Axum `Router` exposing `/`, `/health`, `/state`, and `/ws`.
pub fn build_router(state: TelemetryState) -> Router {
    Router::new()
        .route("/", get(dashboard_handler))
        .route("/health", get(health_handler))
        .route("/state", get(state_handler))
        .route("/ws", get(ws_handler))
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

async fn ws_handler(ws: WebSocketUpgrade, State(state): State<TelemetryState>) -> Response {
    let rx = state.rx.clone();
    ws.on_upgrade(move |socket| handle_ws_client(socket, rx))
}

async fn handle_ws_client(mut socket: WebSocket, mut rx: watch::Receiver<TelemetrySnapshot>) {
    // Push current snapshot immediately upon connect.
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
    let addr: SocketAddr = bind_addr
        .parse()
        .map_err(|e: std::net::AddrParseError| TelemetryError::InvalidAddress {
            addr: bind_addr.to_string(),
            reason: e.to_string(),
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
    use tokio::io::{AsyncReadExt, AsyncWriteExt};
    use tokio::net::TcpStream;

    async fn http_get(addr: SocketAddr, path: &str) -> (u16, String) {
        let mut stream = TcpStream::connect(addr).await.expect("connect");
        let req = format!(
            "GET {path} HTTP/1.1\r\nHost: {addr}\r\nConnection: close\r\n\r\n"
        );
        stream.write_all(req.as_bytes()).await.expect("write");
        let mut resp = String::new();
        stream.read_to_string(&mut resp).await.expect("read");
        let (head, body) = resp.split_once("\r\n\r\n").expect("http split");
        let status_line = head.lines().next().expect("status line");
        let code: u16 = status_line
            .split_whitespace()
            .nth(1)
            .expect("status code")
            .parse()
            .expect("u16");
        (code, body.to_string())
    }

    #[tokio::test]
    async fn health_state_and_dashboard_endpoints() {
        let initial = TelemetrySnapshot::initial("rustrbo-test", LocomotionMode::Quadruped);
        let (publisher, state) = TelemetryState::channel(initial);
        let server = spawn_server("127.0.0.1:0", state).await.expect("spawn");
        let addr = server.local_addr();

        // Initial Init state -> /health 200 OK
        let (code, body) = http_get(addr, "/health").await;
        assert_eq!(code, 200);
        let health: HealthResponse = serde_json::from_str(&body).expect("json health");
        assert_eq!(health.status, HealthLabel::Ok);
        assert_eq!(health.safety_state, SafetyState::Init);

        // Publish Autonomous update -> reflected in /state
        let mut next = publisher.current();
        next.health = HealthStatus::new(
            SafetyState::Autonomous,
            None,
            TimestampNs::from_millis(500),
        );
        next.tick_count = 42;
        next.perception_active = true;
        publisher.publish(next.clone());

        let (code, state_body) = http_get(addr, "/state").await;
        assert_eq!(code, 200);
        let decoded: TelemetrySnapshot = serde_json::from_str(&state_body).expect("json state");
        assert_eq!(decoded, next);

        // Publish EmergencyStop -> /health returns 503 Degraded
        let mut estop = publisher.current();
        estop.health = HealthStatus::new(
            SafetyState::EmergencyStop,
            Some(FaultKind::CollisionImminent),
            TimestampNs::from_millis(600),
        );
        publisher.publish(estop);
        let (code, health_body) = http_get(addr, "/health").await;
        assert_eq!(code, 503);
        let bad_health: HealthResponse = serde_json::from_str(&health_body).expect("json");
        assert_eq!(bad_health.status, HealthLabel::Degraded);
        assert_eq!(bad_health.active_fault, Some(FaultKind::CollisionImminent));

        // Embedded dashboard HTML served at /
        let (code, html) = http_get(addr, "/").await;
        assert_eq!(code, 200);
        assert!(html.contains("RustRbo Live Diagnostics"));
        assert!(html.contains("/ws"));

        server.shutdown().await.expect("shutdown");
    }

    #[tokio::test]
    async fn invalid_bind_address_returns_error() {
        let (_, state) =
            TelemetryState::channel(TelemetrySnapshot::initial("bad", LocomotionMode::Wheeled));
        let res = spawn_server("not-an-addr", state).await;
        assert!(matches!(res, Err(TelemetryError::InvalidAddress { .. })));
    }
}
