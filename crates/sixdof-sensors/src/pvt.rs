use sixdof_dynamics::{body_to_ned, RigidBody6Dof, SimError};

/// Ideal position and velocity in local north/east/down coordinates.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PvtSample {
    /// Position in meters.
    pub position_ned: [f64; 3],
    /// Velocity in meters per second.
    pub velocity_ned: [f64; 3],
}

/// Samples the current simulated state.
///
/// Returns an error for a non-finite position or an invalid velocity or attitude.
pub fn ideal_pvt(state: &RigidBody6Dof) -> Result<PvtSample, SimError> {
    if !state.pos_ned.into_iter().all(f64::is_finite) {
        return Err(SimError::NonFiniteState);
    }
    Ok(PvtSample {
        position_ned: state.pos_ned,
        velocity_ned: body_to_ned(state.quat_nb, state.vel_b)?,
    })
}

/// A sample delivered on the simulation clock.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PvtObservation {
    pub sample: PvtSample,
    pub measurement_ns: u64,
    pub deadline_ns: u64,
    pub delivery_ns: u64,
}

/// A rejected insertion into a PVT queue.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PvtQueueError {
    Full,
    DeadlineOverflow,
    MeasurementOutOfOrder,
    DeadlineOutOfOrder,
}

impl std::fmt::Display for PvtQueueError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            Self::Full => "PVT queue is full",
            Self::DeadlineOverflow => "PVT deadline exceeds the simulation clock range",
            Self::MeasurementOutOfOrder => "PVT measurement precedes the last accepted measurement",
            Self::DeadlineOutOfOrder => "PVT deadline precedes a queued deadline",
        })
    }
}

impl std::error::Error for PvtQueueError {}
