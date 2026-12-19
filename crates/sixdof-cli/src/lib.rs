#![forbid(unsafe_code)]

//! Configuration for deterministic offline scenarios.

mod config;

pub use config::{ConfigError, Scenario, SensorConfig};

mod simulation;

pub use simulation::Simulation;
