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
    /// Restoring the rigid-body mass properties failed.
    Dynamics(sixdof_dynamics::SimError),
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
