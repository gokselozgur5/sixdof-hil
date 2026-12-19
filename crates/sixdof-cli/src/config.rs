use std::num::NonZeroU64;

use sixdof_dynamics::SimClock;

/// Canonical input to an offline simulation.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Scenario {
    pub seed: u64,
    pub clock: SimClock,
    pub sensors: Vec<SensorConfig>,
}

/// A fixed sensor schedule in simulation time.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct SensorConfig {
    pub id: String,
    pub period_ns: NonZeroU64,
}
