use sixdof_dynamics::{ned_to_body, SimError};

/// Returns vehicle velocity relative to air in body forward/right/down axes.
///
/// Both velocities are in meters per second. Wind is the air velocity in
/// local north/east/down axes. The Hamilton quaternion `quat_nb` maps body
/// axes to NED and is normalized by the frame transform.
///
/// # Errors
/// Returns [SimError::QuaternionDegenerate] for a zero quaternion and
/// [SimError::NonFiniteState] for non-finite inputs or arithmetic overflow.
pub fn relative_air_velocity(
    vel_b: [f64; 3],
    wind_ned: [f64; 3],
    quat_nb: [f64; 4],
) -> Result<[f64; 3], SimError> {
    let wind_b = ned_to_body(quat_nb, wind_ned)?;
    let [u, v, w] = vel_b;
    let relative_b = [u - wind_b[0], v - wind_b[1], w - wind_b[2]];
    if relative_b.into_iter().all(f64::is_finite) {
        Ok(relative_b)
    } else {
        Err(SimError::NonFiniteState)
    }
}
