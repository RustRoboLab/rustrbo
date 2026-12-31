//! Inference engine backends: deterministic mock for SIL/CI and ONNX Runtime hook.

use std::time::Duration;

use rustrbo_core::sensors::{Detection, PerceptionFrame};
use rustrbo_core::traits::{CoreError, InferenceEngine};
use rustrbo_core::units::TimestampNs;
use serde::{Deserialize, Serialize};

/// Deterministic mock inference engine for unit tests and headless SIL runs.
pub struct MockInferenceEngine {
    model_name: String,
    detections: Vec<Detection>,
    simulated_latency: Duration,
    always_fail: bool,
    last_frame_id: u64,
}

impl MockInferenceEngine {
    pub fn new(model_name: impl Into<String>, detections: Vec<Detection>) -> Self {
        Self {
            model_name: model_name.into(),
            detections,
            simulated_latency: Duration::ZERO,
            always_fail: false,
            last_frame_id: 0,
        }
    }

    pub fn with_sleep(mut self, latency: Duration) -> Self {
        self.simulated_latency = latency;
        self
    }

    pub fn always_fail(mut self, fail: bool) -> Self {
        self.always_fail = fail;
        self
    }

    #[inline]
    pub const fn last_frame_id(&self) -> u64 {
        self.last_frame_id
    }
}

impl InferenceEngine for MockInferenceEngine {
    fn infer(&mut self, frame_id: u64, now: TimestampNs) -> Result<PerceptionFrame, CoreError> {
        self.last_frame_id = frame_id;
        if !self.simulated_latency.is_zero() {
            std::thread::sleep(self.simulated_latency);
        }
        if self.always_fail {
            return Err(CoreError::HardwareFault);
        }
        let latency_ms = self.simulated_latency.as_secs_f32() * 1000.0;
        let mut frame = PerceptionFrame::new(now, latency_ms);
        for det in &self.detections {
            if !frame.push(*det) {
                break;
            }
        }
        Ok(frame)
    }

    fn model_name(&self) -> &str {
        &self.model_name
    }
}

/// Configuration for the optional ONNX Runtime (`ort`) perception backend.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct OnnxEngineConfig {
    pub model_path: String,
    pub input_width: u32,
    pub input_height: u32,
    pub use_gpu: bool,
}

/// Placeholder wrapper prepared for linking `ort` (ONNX Runtime) behind `--features onnx`.
///
/// Returns `CoreError::NotReady` until a real `ort::Session` is attached, ensuring
/// clean compilation without requiring libonnxruntime binaries during CI/SIL builds.
pub struct OnnxInferenceEngine {
    config: OnnxEngineConfig,
}

impl OnnxInferenceEngine {
    pub fn new(config: OnnxEngineConfig) -> Result<Self, CoreError> {
        if config.model_path.trim().is_empty()
            || config.input_width == 0
            || config.input_height == 0
        {
            return Err(CoreError::InvalidInput);
        }
        Ok(Self { config })
    }

    #[inline]
    pub fn config(&self) -> &OnnxEngineConfig {
        &self.config
    }
}

impl InferenceEngine for OnnxInferenceEngine {
    fn infer(&mut self, _frame_id: u64, _now: TimestampNs) -> Result<PerceptionFrame, CoreError> {
        Err(CoreError::NotReady)
    }

    fn model_name(&self) -> &str {
        &self.config.model_path
    }
}
