use sixdof_dynamics::{RigidBody6Dof, SimError};
use sixdof_env::relative_air_velocity;

/// Returns vehicle velocity relative to the air in body forward/right/down axes.
/// Wind is expressed in north/east/down axes. All velocities are in m/s.
///
/// # Errors
/// Forwards frame transform and velocity errors from [relative_air_velocity].
pub fn body_air_velocity(state: &RigidBody6Dof, wind_ned: [f64; 3]) -> Result<[f64; 3], SimError> {
    relative_air_velocity(state.vel_b, wind_ned, state.quat_nb)
}
