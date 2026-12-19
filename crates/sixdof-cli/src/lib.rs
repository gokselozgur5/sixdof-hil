#![forbid(unsafe_code)]

//! Configuration and execution for deterministic offline scenarios.

mod config;
mod runner;
mod simulation;

pub use config::{ConfigError, Scenario, SensorConfig};
pub use runner::{run, step_acknowledged, RunError, RunFailure};
pub use simulation::Simulation;
