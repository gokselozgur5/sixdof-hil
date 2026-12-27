//! Save and restore a complete scenario at a sensor boundary.

/// Model revision stored with every scenario checkpoint.
pub const CHECKPOINT_MODEL_REVISION: u32 = 1;

/// Failure to save or restore a scenario checkpoint.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CheckpointError {
    /// The current clock is not aligned to a configured sensor period.
    NotAtSensorBoundary,
    /// The checkpoint was saved by a different model revision.
    IncompatibleModelRevision { expected: u32, found: u32 },
    /// The saved body or clock cannot be resumed, or restoring the rigid-body
    /// mass properties failed.
    Dynamics(sixdof_dynamics::SimError),
}

impl std::fmt::Display for CheckpointError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::NotAtSensorBoundary => f.write_str("clock is not at a sensor boundary"),
            Self::IncompatibleModelRevision { expected, found } => write!(
                f,
                "checkpoint model revision {found} is incompatible, expected {expected}"
            ),
            Self::Dynamics(error) => write!(f, "checkpoint restore failed: {error}"),
        }
    }
}

impl std::error::Error for CheckpointError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Dynamics(error) => Some(error),
            _ => None,
        }
    }
}

/// Pending local exchange captured with a scenario checkpoint.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ExchangeSnapshot<C> {
    pub tick: u64,
    pub pending: Option<C>,
    pub closed: bool,
    pub responses: u64,
}

/// Complete scenario state saved at a sensor boundary.
#[derive(Clone, Debug, PartialEq)]
pub struct ScenarioCheckpoint<F, Q, G, C> {
    pub model_revision: u32,
    pub seed: u64,
    pub simulation: crate::simulation::SimulationSnapshot,
    pub filter: F,
    pub latency: Q,
    pub generator: G,
    pub exchange: ExchangeSnapshot<C>,
}

/// Returns whether `time_ns` lands on any configured sensor period.
pub fn at_sensor_boundary(scenario: &crate::Scenario, time_ns: u64) -> bool {
    scenario
        .sensors
        .iter()
        .any(|sensor| time_ns.is_multiple_of(sensor.period_ns.get()))
}

/// Saves filter, latency, generator and exchange state at a sensor boundary.
pub fn save_checkpoint<F, Q, G, C>(
    scenario: &crate::Scenario,
    simulation: &crate::Simulation,
    filter: F,
    latency: Q,
    generator: G,
    adapter: &crate::adapter::ControllerAdapter<C>,
) -> Result<ScenarioCheckpoint<F, Q, G, C>, CheckpointError>
where
    C: Clone,
{
    if !at_sensor_boundary(scenario, simulation.clock.time_ns) {
        return Err(CheckpointError::NotAtSensorBoundary);
    }
    Ok(ScenarioCheckpoint {
        model_revision: CHECKPOINT_MODEL_REVISION,
        seed: scenario.seed,
        simulation: simulation.snapshot(),
        filter,
        latency,
        generator,
        exchange: adapter.capture_exchange(),
    })
}

/// Restored plant, adapter and saved sensor state.
pub struct RestoredScenario<F, Q, G, C> {
    pub simulation: crate::Simulation,
    pub adapter: crate::adapter::ControllerAdapter<C>,
    pub filter: F,
    pub latency: Q,
    pub generator: G,
}

/// Restores a checkpoint or refuses an incompatible model revision.
///
/// The saved body and clock are then checked by [crate::Simulation::restore],
/// whose error is returned as [CheckpointError::Dynamics].
pub fn restore_checkpoint<F, Q, G, C>(
    checkpoint: ScenarioCheckpoint<F, Q, G, C>,
) -> Result<RestoredScenario<F, Q, G, C>, CheckpointError> {
    if checkpoint.model_revision != CHECKPOINT_MODEL_REVISION {
        return Err(CheckpointError::IncompatibleModelRevision {
            expected: CHECKPOINT_MODEL_REVISION,
            found: checkpoint.model_revision,
        });
    }
    let simulation =
        crate::Simulation::restore(checkpoint.simulation).map_err(CheckpointError::Dynamics)?;
    Ok(RestoredScenario {
        simulation,
        adapter: crate::adapter::ControllerAdapter::restore_exchange(checkpoint.exchange),
        filter: checkpoint.filter,
        latency: checkpoint.latency,
        generator: checkpoint.generator,
    })
}
