use crate::body_air_velocity;
use sixdof_dynamics::{RigidBody6Dof, SimError};

/// Aerodynamic quantities derived from vehicle velocity relative to the air.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AirData {
    /// Relative velocity in body forward/right/down axes, in m/s.
    pub velocity_b: [f64; 3],
    pub speed_mps: f64,
    /// Angle of attack in radians, positive toward body down from forward.
    pub alpha_rad: f64,
    /// Sideslip in radians, positive toward body right.
    pub beta_rad: f64,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AirDataError {
    Velocity(SimError),
    Overflow,
}

/// Derives air data for the current state and NED wind in m/s.
/// Attack is zero on the lateral axis and positive pi directly backward.
/// Both angles are zero at rest.
///
/// # Errors
/// Rejects invalid relative velocity and overflowing speed.
pub fn air_data(state: &RigidBody6Dof, wind_ned: [f64; 3]) -> Result<AirData, AirDataError> {
    let velocity_b = body_air_velocity(state, wind_ned).map_err(AirDataError::Velocity)?;
    let [u, v, w] = velocity_b;
    let longitudinal_speed = u.hypot(w);
    let speed_mps = longitudinal_speed.hypot(v);
    if !speed_mps.is_finite() {
        return Err(AirDataError::Overflow);
    }
    let alpha_rad = if longitudinal_speed == 0.0 {
        0.0
    } else {
        (w + 0.0).atan2(u)
    };
    let beta_rad = (v + 0.0).atan2(longitudinal_speed);
    Ok(AirData {
        velocity_b,
        speed_mps,
        alpha_rad,
        beta_rad,
    })
}
