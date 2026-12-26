use crate::{
    air_data, AirDataError, StallBlend, TableError, WingCoefficients, WingLoadError, WingReference,
    WingTable,
};
use sixdof_dynamics::RigidBody6Dof;
use sixdof_env::{AppliedLoad, IsaAtmosphere};
use std::fmt;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum WingError {
    AirData(AirDataError),
    Table(TableError),
    Load(WingLoadError),
}

impl fmt::Display for WingError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::AirData(error) => write!(f, "wing air data failed: {error}"),
            Self::Table(error) => write!(f, "wing coefficient lookup failed: {error}"),
            Self::Load(error) => write!(f, "wing load failed: {error}"),
        }
    }
}

impl std::error::Error for WingError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::AirData(error) => Some(error),
            Self::Table(error) => Some(error),
            Self::Load(error) => Some(error),
        }
    }
}

/// Evaluates the wing at the current simulation state and NED wind in m/s.
///
/// The caller supplies the state at its current integer simulation tick.
/// At rest, the center coefficients apply and the dimensioned load is zero.
pub fn wing_load(
    state: &RigidBody6Dof,
    wind_ned: [f64; 3],
    atmosphere: IsaAtmosphere,
    table: &WingTable,
    reference: WingReference,
) -> Result<(WingCoefficients, AppliedLoad), WingError> {
    evaluate_load(state, wind_ned, atmosphere, reference, |alpha, beta| {
        table.evaluate(alpha, beta)
    })
}

/// Evaluates blended wing coefficients and body loads at the current simulation
/// tick for the supplied state and NED wind in m/s.
pub fn stalled_wing_load(
    state: &RigidBody6Dof,
    wind_ned: [f64; 3],
    atmosphere: IsaAtmosphere,
    blend: &StallBlend,
    reference: WingReference,
) -> Result<(WingCoefficients, AppliedLoad), WingError> {
    evaluate_load(state, wind_ned, atmosphere, reference, |alpha, beta| {
        blend.evaluate(alpha, beta)
    })
}

fn evaluate_load(
    state: &RigidBody6Dof,
    wind_ned: [f64; 3],
    atmosphere: IsaAtmosphere,
    reference: WingReference,
    coefficients_at: impl FnOnce(f64, f64) -> Result<WingCoefficients, TableError>,
) -> Result<(WingCoefficients, AppliedLoad), WingError> {
    let air = air_data(state, wind_ned, atmosphere).map_err(WingError::AirData)?;
    let coefficients = coefficients_at(air.alpha_rad, air.beta_rad).map_err(WingError::Table)?;
    let load = reference
        .load(air.dynamic_pressure_pa, coefficients)
        .map_err(WingError::Load)?;
    Ok((coefficients, load))
}
