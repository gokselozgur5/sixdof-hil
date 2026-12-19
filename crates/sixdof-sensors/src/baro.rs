use sixdof_env::isa_atmosphere;

// Inclusive upper bound of the atmosphere model, in geopotential meters.
const MAX_ALTITUDE_M: f64 = 84_852.0;

/// Errors from simulating barometric pressure or deriving altitude.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BarometerError {
    /// Geopotential altitude must be finite and within the ISA model's range.
    InvalidAltitude,
}

/// Simulate ideal static pressure in pascals at an ISA geopotential altitude.
///
/// # Errors
/// Returns [BarometerError::InvalidAltitude] outside 0 to 84,852 meters,
/// inclusive, or for a nonfinite altitude.
pub fn simulated_pressure(altitude_m: f64) -> Result<f64, BarometerError> {
    if !(0.0..=MAX_ALTITUDE_M).contains(&altitude_m) {
        return Err(BarometerError::InvalidAltitude);
    }
    isa_atmosphere(altitude_m)
        .ok()
        .flatten()
        .map(|state| state.pressure_pa)
        .ok_or(BarometerError::InvalidAltitude)
}
