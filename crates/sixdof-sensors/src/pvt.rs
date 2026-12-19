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
