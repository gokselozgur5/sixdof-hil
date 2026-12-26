#![forbid(unsafe_code)]

//! Configuration and execution for deterministic offline scenarios.

mod adapter;
mod allan_fit;
mod batch;
mod checkpoint;
mod compare;
mod config;
mod replay;
mod resume_batch;
mod runner;
mod simulation;
mod summarize;
mod sweep;
mod wire_digest;

pub use adapter::{AdapterError, AdapterFailure, ControllerAdapter};
pub use allan_fit::{evaluate, fit_power_law, FitEvent, FIT_RANGE_S, MIN_CLUSTERS};
pub use batch::{run_batch, CaseReport};
pub use checkpoint::{
    at_sensor_boundary, restore_checkpoint, save_checkpoint, CheckpointError, ExchangeSnapshot,
    RestoredScenario, ScenarioCheckpoint, CHECKPOINT_MODEL_REVISION,
};
pub use compare::{
    compare_trials, CompareError, MetricDelta, MetricField, OmittedCase, OutcomeChange,
    SeedMismatch, TrialComparison, TrialSide,
};
pub use config::{ConfigError, Scenario, SensorConfig};
pub use replay::{
    record_local, replay_local, LocalDecision, LocalTranscript, ReplayError, ReplayFailure,
};
pub use resume_batch::write_resumable_batch;
pub use runner::{run, step_acknowledged, RunError, RunFailure};
pub use simulation::{Simulation, SimulationSnapshot};
pub use summarize::{
    summarize_trials, LinkedExtremum, MetricSummary, OutcomeReason, ReasonSeedCount,
    SummarizeError, TrialSummary,
};

pub use sweep::{replay_case, CaseManifest, CaseState};
pub use wire_digest::{
    locate_divergence, pack_trace_blocks, TraceBlock, TraceMismatch, TraceTick, STATE_RECORD_LEN,
    TICK_RECORD_LEN, TRACE_BLOCK_TICKS, WIRE_FRAME_LEN,
};
