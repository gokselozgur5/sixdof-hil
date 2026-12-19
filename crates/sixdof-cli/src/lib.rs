#![forbid(unsafe_code)]

//! Configuration and execution for deterministic offline scenarios.

mod batch;
mod config;
mod runner;
mod simulation;
mod sweep;

pub use batch::{run_batch, CaseReport};
pub use config::{ConfigError, Scenario, SensorConfig};
pub use runner::{run, step_acknowledged, RunError, RunFailure};
pub use simulation::Simulation;

pub use sweep::{replay_case, CaseManifest, CaseState};
