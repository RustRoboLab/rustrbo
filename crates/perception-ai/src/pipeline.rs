//! Zero-copy drop-oldest image mailbox, confidence filtering, and async worker.

use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};

use rustrbo_core::sensors::PerceptionFrame;
use rustrbo_core::traits::{CoreError, InferenceEngine};
use rustrbo_core::units::TimestampNs;
use serde::{Deserialize, Serialize};
use tokio::sync::Notify;
use tokio::task::JoinHandle;

/// Zero-copy shared camera frame passed from producers to the AI worker.
#[derive(Clone, Debug)]
pub struct ImageFrame {
    pub frame_id: u64,
    pub timestamp: TimestampNs,
    pub width: u32,
    pub height: u32,
    pub data: Arc<[u8]>,
}

impl ImageFrame {
    pub fn new(
        frame_id: u64,
        timestamp: TimestampNs,
        width: u32,
        height: u32,
        data: Arc<[u8]>,
    ) -> Self {
        Self {
            frame_id,
            timestamp,
            width,
            height,
            data,
        }
    }
}

struct MailboxState {
    latest: Mutex<Option<ImageFrame>>,
    notify: Notify,
    closed: AtomicBool,
    submitted: AtomicU64,
    dropped: AtomicU64,
}

/// Non-blocking producer handle that overwrites stale unconsumed frames.
#[derive(Clone)]
pub struct DropOldestSender {
    state: Arc<MailboxState>,
}

impl DropOldestSender {
    /// Submits `frame` without blocking. If an older frame is still waiting, it is dropped.
    ///
    /// Returns `true` if queued, or `false` if the receiver has closed.
    pub fn send(&self, frame: ImageFrame) -> bool {
        if self.state.closed.load(Ordering::Acquire) {
            return false;
        }
        self.state.submitted.fetch_add(1, Ordering::Relaxed);
        let replaced = match self.state.latest.lock() {
            Ok(mut guard) => guard.replace(frame).is_some(),
            Err(poisoned) => poisoned.into_inner().replace(frame).is_some(),
        };
        if replaced {
            self.state.dropped.fetch_add(1, Ordering::Relaxed);
        }
        self.state.notify.notify_one();
        true
    }

    /// Signals the worker to exit after finishing any in-flight inference.
    pub fn close(&self) {
        self.state.closed.store(true, Ordering::Release);
        self.state.notify.notify_one();
    }

    #[inline]
    pub fn submitted_count(&self) -> u64 {
        self.state.submitted.load(Ordering::Relaxed)
    }

    #[inline]
    pub fn dropped_count(&self) -> u64 {
        self.state.dropped.load(Ordering::Relaxed)
    }
}

/// Async consumer reading always the newest submitted frame.
pub struct DropOldestReceiver {
    state: Arc<MailboxState>,
}

impl DropOldestReceiver {
    /// Awaits and takes the newest available frame, returning `None` when closed and empty.
    pub async fn recv(&mut self) -> Option<ImageFrame> {
        loop {
            let notified = self.state.notify.notified();
            let frame = match self.state.latest.lock() {
                Ok(mut guard) => guard.take(),
                Err(poisoned) => poisoned.into_inner().take(),
            };
            if let Some(f) = frame {
                return Some(f);
            }
            if self.state.closed.load(Ordering::Acquire) {
                return None;
            }
            notified.await;
        }
    }
}

/// Creates a bounded 1-slot zero-copy drop-oldest frame mailbox.
pub fn drop_oldest_channel() -> (DropOldestSender, DropOldestReceiver) {
    let state = Arc::new(MailboxState {
        latest: Mutex::new(None),
        notify: Notify::new(),
        closed: AtomicBool::new(false),
        submitted: AtomicU64::new(0),
        dropped: AtomicU64::new(0),
    });
    (
        DropOldestSender {
            state: Arc::clone(&state),
        },
        DropOldestReceiver { state },
    )
}

/// Reason perception degraded from AI-assisted to LiDAR-only mode.
#[derive(Copy, Clone, Debug, Eq, PartialEq, Hash, Serialize, Deserialize)]
pub enum FallbackReason {
    NoOutputYet,
    StaleOutput,
    InferenceError(CoreError),
    ConsecutiveErrors,
    Disabled,
}

/// Current operating mode of the perception subsystem.
#[derive(Copy, Clone, Debug, Eq, PartialEq, Hash, Serialize, Deserialize)]
pub enum PerceptionMode {
    AiActive,
    LidarOnlyFallback { reason: FallbackReason },
}

/// Thresholding and health policy for the perception pipeline.
#[derive(Copy, Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct PerceptionConfig {
    pub min_confidence: f32,
    pub uncertain_low: f32,
    pub uncertain_high: f32,
    pub max_output_age_ms: u64,
    pub max_consecutive_errors: u32,
}

impl Default for PerceptionConfig {
    fn default() -> Self {
        Self {
            min_confidence: 0.50,
            uncertain_low: 0.30,
            uncertain_high: 0.60,
            max_output_age_ms: 250,
            max_consecutive_errors: 3,
        }
    }
}

/// Processed output published by `PerceptionWorker`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct PerceptionOutput {
    pub frame_id: u64,
    pub raw_frame: PerceptionFrame,
    pub accepted: PerceptionFrame,
    pub needs_edge_case_tag: bool,
    pub mode: PerceptionMode,
    pub model_name: String,
}

/// Runtime counters for observability and telemetry.
#[derive(Copy, Clone, Debug, Default, Eq, PartialEq, Serialize, Deserialize)]
pub struct WorkerStats {
    pub frames_submitted: u64,
    pub frames_dropped: u64,
    pub frames_processed: u64,
    pub errors: u64,
}

struct SharedStatus {
    latest_output: Mutex<Option<PerceptionOutput>>,
    consecutive_errors: AtomicU64,
    processed: AtomicU64,
    errors: AtomicU64,
    last_error: Mutex<Option<CoreError>>,
}

/// Cloneable handle used by camera producers and System 1 consumers.
#[derive(Clone)]
pub struct PerceptionHandle {
    sender: DropOldestSender,
    status: Arc<SharedStatus>,
    config: PerceptionConfig,
}

impl PerceptionHandle {
    /// Submits a new camera frame without ever blocking the producer.
    pub fn submit_frame(&self, frame: ImageFrame) -> bool {
        self.sender.send(frame)
    }

    /// Returns the newest processed perception output, if any.
    pub fn latest_output(&self) -> Option<PerceptionOutput> {
        match self.status.latest_output.lock() {
            Ok(guard) => guard.clone(),
            Err(poisoned) => poisoned.into_inner().clone(),
        }
    }

    /// Evaluates whether AI output is fresh and healthy or if the robot should rely on LiDAR only.
    pub fn effective_mode(&self, now: TimestampNs) -> PerceptionMode {
        let streak = self.status.consecutive_errors.load(Ordering::Relaxed);
        if streak >= u64::from(self.config.max_consecutive_errors) {
            return PerceptionMode::LidarOnlyFallback {
                reason: FallbackReason::ConsecutiveErrors,
            };
        }

        let Some(out) = self.latest_output() else {
            let err = match self.status.last_error.lock() {
                Ok(g) => *g,
                Err(p) => *p.into_inner(),
            };
            return match err {
                Some(e) => PerceptionMode::LidarOnlyFallback {
                    reason: FallbackReason::InferenceError(e),
                },
                None => PerceptionMode::LidarOnlyFallback {
                    reason: FallbackReason::NoOutputYet,
                },
            };
        };

        if out.accepted.timestamp.elapsed_ms(now) > self.config.max_output_age_ms {
            return PerceptionMode::LidarOnlyFallback {
                reason: FallbackReason::StaleOutput,
            };
        }

        out.mode
    }

    /// Returns current frame processing and drop statistics.
    pub fn stats(&self) -> WorkerStats {
        WorkerStats {
            frames_submitted: self.sender.submitted_count(),
            frames_dropped: self.sender.dropped_count(),
            frames_processed: self.status.processed.load(Ordering::Relaxed),
            errors: self.status.errors.load(Ordering::Relaxed),
        }
    }

    /// Signals the background worker to stop cleanly.
    pub fn close(&self) {
        self.sender.close();
    }
}

/// Async background worker driving any `InferenceEngine` implementation.
pub struct PerceptionWorker {
    task: JoinHandle<WorkerStats>,
    sender: DropOldestSender,
}

impl PerceptionWorker {
    /// Spawns the async perception worker task consuming frames from a drop-oldest mailbox.
    pub fn spawn(
        mut engine: Box<dyn InferenceEngine + Send>,
        config: PerceptionConfig,
    ) -> (PerceptionHandle, Self) {
        let (sender, mut receiver) = drop_oldest_channel();
        let status = Arc::new(SharedStatus {
            latest_output: Mutex::new(None),
            consecutive_errors: AtomicU64::new(0),
            processed: AtomicU64::new(0),
            errors: AtomicU64::new(0),
            last_error: Mutex::new(None),
        });

        let task_sender = sender.clone();
        let task_status = Arc::clone(&status);

        let task = tokio::spawn(async move {
            while let Some(frame) = receiver.recv().await {
                let model_name = engine.model_name().to_string();
                match engine.infer(frame.frame_id, frame.timestamp) {
                    Ok(raw_frame) => {
                        let accepted = filter_by_confidence(&raw_frame, config.min_confidence);
                        let needs_edge_case_tag = raw_frame
                            .has_uncertain_detection(config.uncertain_low, config.uncertain_high);

                        let output = PerceptionOutput {
                            frame_id: frame.frame_id,
                            raw_frame,
                            accepted,
                            needs_edge_case_tag,
                            mode: PerceptionMode::AiActive,
                            model_name,
                        };

                        task_status.consecutive_errors.store(0, Ordering::Relaxed);
                        task_status.processed.fetch_add(1, Ordering::Relaxed);
                        match task_status.last_error.lock() {
                            Ok(mut g) => *g = None,
                            Err(p) => *p.into_inner() = None,
                        }
                        match task_status.latest_output.lock() {
                            Ok(mut g) => *g = Some(output),
                            Err(p) => *p.into_inner() = Some(output),
                        }
                    }
                    Err(err) => {
                        task_status.errors.fetch_add(1, Ordering::Relaxed);
                        let streak = task_status
                            .consecutive_errors
                            .fetch_add(1, Ordering::Relaxed)
                            .saturating_add(1);
                        match task_status.last_error.lock() {
                            Ok(mut g) => *g = Some(err),
                            Err(p) => *p.into_inner() = Some(err),
                        }
                        if streak >= u64::from(config.max_consecutive_errors) {
                            match task_status.latest_output.lock() {
                                Ok(mut g) => {
                                    if let Some(prev) = g.as_mut() {
                                        prev.mode = PerceptionMode::LidarOnlyFallback {
                                            reason: FallbackReason::ConsecutiveErrors,
                                        };
                                    }
                                }
                                Err(p) => {
                                    if let Some(prev) = p.into_inner().as_mut() {
                                        prev.mode = PerceptionMode::LidarOnlyFallback {
                                            reason: FallbackReason::ConsecutiveErrors,
                                        };
                                    }
                                }
                            }
                        }
                    }
                }
                // Yield cooperatively so high-rate mock engines don't starve other tasks.
                tokio::task::yield_now().await;
            }

            WorkerStats {
                frames_submitted: task_sender.submitted_count(),
                frames_dropped: task_sender.dropped_count(),
                frames_processed: task_status.processed.load(Ordering::Relaxed),
                errors: task_status.errors.load(Ordering::Relaxed),
            }
        });

        let handle = PerceptionHandle {
            sender: sender.clone(),
            status,
            config,
        };
        (handle, Self { task, sender })
    }

    /// Closes the mailbox and awaits worker shutdown.
    pub async fn shutdown(self) -> WorkerStats {
        self.sender.close();
        self.task.await.unwrap_or_default()
    }
}

fn filter_by_confidence(raw: &PerceptionFrame, min_confidence: f32) -> PerceptionFrame {
    let mut filtered = PerceptionFrame::new(raw.timestamp, raw.inference_latency_ms);
    for det in raw.as_slice().iter().flatten() {
        if det.confidence.is_finite() && det.confidence >= min_confidence {
            let _ = filtered.push(*det);
        }
    }
    filtered
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::backends::MockInferenceEngine;
    use rustrbo_core::sensors::{BoundingBox2D, Detection, DetectionClass};
    use rustrbo_core::units::Meters;
    use std::time::Duration;

    fn sample_image(id: u64, ts_ms: u64) -> ImageFrame {
        ImageFrame::new(
            id,
            TimestampNs::from_millis(ts_ms),
            64,
            64,
            Arc::from(vec![0u8; 64 * 64]),
        )
    }

    #[test]
    fn drop_oldest_mailbox_keeps_only_newest_frame() {
        let (tx, mut rx) = drop_oldest_channel();
        assert!(tx.send(sample_image(1, 10)));
        assert!(tx.send(sample_image(2, 20)));
        assert!(tx.send(sample_image(3, 30)));
        assert_eq!(tx.submitted_count(), 3);
        assert_eq!(tx.dropped_count(), 2);

        let rt = tokio::runtime::Builder::new_current_thread()
            .build()
            .expect("rt");
        let got = rt.block_on(rx.recv()).expect("frame 3");
        assert_eq!(got.frame_id, 3);
        tx.close();
        assert!(rt.block_on(rx.recv()).is_none());
    }

    #[tokio::test]
    async fn slow_inference_does_not_block_producer_and_drops_stale_frames() {
        let engine = MockInferenceEngine::new(
            "mock-slow-yolo",
            vec![Detection {
                class: DetectionClass::Obstacle,
                confidence: 0.85,
                bbox: BoundingBox2D::default(),
                distance_estimate: Some(Meters::new(1.5)),
            }],
        )
        .with_sleep(Duration::from_millis(40));

        let (handle, worker) =
            PerceptionWorker::spawn(Box::new(engine), PerceptionConfig::default());

        let start = std::time::Instant::now();
        for id in 1..=20 {
            assert!(handle.submit_frame(sample_image(id, id * 10)));
        }
        // Submitting 20 frames must return practically instantaneously despite 40ms inference.
        assert!(
            start.elapsed() < Duration::from_millis(20),
            "producer blocked: {:?}",
            start.elapsed()
        );

        tokio::time::sleep(Duration::from_millis(120)).await;
        let stats = worker.shutdown().await;
        assert_eq!(stats.frames_submitted, 20);
        assert!(
            stats.frames_dropped > 0,
            "expected stale frames to be dropped"
        );
        assert!(stats.frames_processed >= 1);
        let latest = handle.latest_output().expect("latest output");
        assert_eq!(latest.frame_id, 20);
    }

    #[tokio::test]
    async fn filters_low_confidence_and_flags_uncertain_edge_cases() {
        let detections = vec![
            Detection {
                class: DetectionClass::Person,
                confidence: 0.92,
                bbox: BoundingBox2D::default(),
                distance_estimate: Some(Meters::new(2.2)),
            },
            Detection {
                class: DetectionClass::Stairs,
                confidence: 0.42, // uncertain (0.3..0.6) and below min_confidence (0.5)
                bbox: BoundingBox2D::default(),
                distance_estimate: Some(Meters::new(1.4)),
            },
            Detection {
                class: DetectionClass::Unknown,
                confidence: 0.15, // dropped noise
                bbox: BoundingBox2D::default(),
                distance_estimate: None,
            },
        ];

        let engine = MockInferenceEngine::new("mock-yolo", detections);
        let (handle, worker) =
            PerceptionWorker::spawn(Box::new(engine), PerceptionConfig::default());

        assert!(handle.submit_frame(sample_image(7, 1_000)));
        tokio::time::sleep(Duration::from_millis(30)).await;

        let out = handle.latest_output().expect("output");
        assert_eq!(out.raw_frame.len(), 3);
        assert_eq!(out.accepted.len(), 1);
        assert!(out.needs_edge_case_tag);
        assert_eq!(
            handle.effective_mode(TimestampNs::from_millis(1_100)),
            PerceptionMode::AiActive
        );
        // Stale output beyond 250ms triggers graceful LiDAR-only fallback.
        assert_eq!(
            handle.effective_mode(TimestampNs::from_millis(1_400)),
            PerceptionMode::LidarOnlyFallback {
                reason: FallbackReason::StaleOutput
            }
        );

        let _ = worker.shutdown().await;
    }

    #[tokio::test]
    async fn consecutive_inference_errors_trigger_lidar_fallback() {
        let engine = MockInferenceEngine::new("mock-failing", vec![]).always_fail(true);
        let cfg = PerceptionConfig {
            max_consecutive_errors: 2,
            ..PerceptionConfig::default()
        };
        let (handle, worker) = PerceptionWorker::spawn(Box::new(engine), cfg);

        assert!(handle.submit_frame(sample_image(1, 100)));
        tokio::time::sleep(Duration::from_millis(15)).await;
        assert!(handle.submit_frame(sample_image(2, 200)));
        tokio::time::sleep(Duration::from_millis(15)).await;

        assert_eq!(
            handle.effective_mode(TimestampNs::from_millis(220)),
            PerceptionMode::LidarOnlyFallback {
                reason: FallbackReason::ConsecutiveErrors
            }
        );

        let stats = worker.shutdown().await;
        assert_eq!(stats.errors, 2);
        assert_eq!(stats.frames_processed, 0);
    }
}
