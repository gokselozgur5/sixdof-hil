use crate::{
    air_data, AirDataError, TableError, WingCoefficients, WingLoadError, WingReference, WingTable,
};
use sixdof_dynamics::RigidBody6Dof;
use sixdof_env::{AppliedLoad, IsaAtmosphere};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum WingError {
    AirData(AirDataError),
    Table(TableError),
    Load(WingLoadError),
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
    let air = air_data(state, wind_ned, atmosphere).map_err(WingError::AirData)?;
    let coefficients = table
        .evaluate(air.alpha_rad, air.beta_rad)
        .map_err(WingError::Table)?;
    let load = reference
        .load(air.dynamic_pressure_pa, coefficients)
        .map_err(WingError::Load)?;
    Ok((coefficients, load))
}
