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
