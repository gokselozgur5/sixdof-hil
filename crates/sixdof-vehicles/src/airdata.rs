use crate::body_air_velocity;
use sixdof_dynamics::{RigidBody6Dof, SimError};
use sixdof_env::{air_density, AirPropertiesError, IsaAtmosphere};
use std::fmt;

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
    pub dynamic_pressure_pa: f64,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AirDataError {
    Velocity(SimError),
    Atmosphere(AirPropertiesError),
    Overflow,
}

impl fmt::Display for AirDataError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Velocity(error) => write!(f, "air-relative velocity failed: {error}"),
            Self::Atmosphere(error) => write!(f, "air density failed: {error}"),
            Self::Overflow => f.write_str("air data is too large to represent"),
        }
    }
}

impl std::error::Error for AirDataError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Velocity(error) => Some(error),
            Self::Atmosphere(error) => Some(error),
            Self::Overflow => None,
        }
    }
}

/// Derives air data for the current state and NED wind in m/s.
/// Attack is zero on the lateral axis and positive pi directly backward.
/// Both angles are zero at rest.
///
/// # Errors
/// Rejects invalid atmosphere or relative velocity and overflowing outputs.
pub fn air_data(
    state: &RigidBody6Dof,
    wind_ned: [f64; 3],
    atmosphere: IsaAtmosphere,
) -> Result<AirData, AirDataError> {
    let density = air_density(atmosphere).map_err(AirDataError::Atmosphere)?;
    let velocity_b = body_air_velocity(state, wind_ned).map_err(AirDataError::Velocity)?;
    let [u, v, w] = velocity_b;
    let longitudinal_speed = u.hypot(w);
    let speed_mps = longitudinal_speed.hypot(v);
    // Scale by the square root of density to avoid squaring speed first.
    let scaled_speed = density.sqrt() * speed_mps;
    let dynamic_pressure_pa = (0.5 * scaled_speed) * scaled_speed;
    if !speed_mps.is_finite() || !dynamic_pressure_pa.is_finite() {
        return Err(AirDataError::Overflow);
    }
    let alpha_rad = if longitudinal_speed == 0.0 {
        0.0
    } else {
        (w + 0.0).atan2(u)
    };
    let beta_rad = if longitudinal_speed.is_subnormal() {
        // Recover the ratio before the longitudinal norm rounds to a subnormal.
        let scale = v.abs().max(f64::MIN_POSITIVE);
        ((v + 0.0) / scale).atan2((u / scale).hypot(w / scale))
    } else {
        (v + 0.0).atan2(longitudinal_speed)
    };
    Ok(AirData {
        velocity_b,
        speed_mps,
        alpha_rad,
        beta_rad,
        dynamic_pressure_pa,
    })
}
