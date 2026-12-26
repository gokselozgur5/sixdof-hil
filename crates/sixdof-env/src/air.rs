use std::fmt;

use crate::IsaAtmosphere;

const DRY_AIR_GAS_CONSTANT: f64 = 8314.32 / 28.9644; // J/(kg K), using the ISA constants.
const DRY_AIR_HEAT_CAPACITY_RATIO: f64 = 1.4;

/// Errors from deriving dry-air properties.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AirPropertiesError {
    /// Temperature must be finite and strictly positive.
    InvalidTemperature,
    /// Pressure must be finite and strictly positive.
    InvalidPressure,
    /// A derived property cannot be represented as a positive finite value.
    UnrepresentableOutput,
}

impl fmt::Display for AirPropertiesError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::InvalidTemperature => "air temperature must be finite and positive",
            Self::InvalidPressure => "air pressure must be finite and positive",
            Self::UnrepresentableOutput => "derived air property is not a positive finite value",
        })
    }
}

impl std::error::Error for AirPropertiesError {}

/// Derive ideal-gas density in kilograms per cubic meter from temperature in kelvins
/// and pressure in pascals.
///
/// # Errors
/// Rejects nonpositive or nonfinite inputs and unrepresentable outputs.
pub fn air_density(state: IsaAtmosphere) -> Result<f64, AirPropertiesError> {
    validate_atmosphere(state)?;
    let IsaAtmosphere {
        temperature_k,
        pressure_pa,
    } = state;
    let denominator = DRY_AIR_GAS_CONSTANT * temperature_k;
    let density_kg_m3 = if denominator.is_finite() {
        pressure_pa / denominator
    } else {
        (pressure_pa / temperature_k) / DRY_AIR_GAS_CONSTANT
    };
    if !density_kg_m3.is_finite() || density_kg_m3 <= 0.0 {
        return Err(AirPropertiesError::UnrepresentableOutput);
    }
    Ok(density_kg_m3)
}

/// Derive ideal-gas sound speed in meters per second.
///
/// # Errors
/// Rejects nonpositive or nonfinite temperature or pressure.
pub fn speed_of_sound(state: IsaAtmosphere) -> Result<f64, AirPropertiesError> {
    validate_atmosphere(state)?;
    // Taking the roots separately keeps the product representable for all
    // positive finite temperatures, including subnormal inputs.
    Ok((DRY_AIR_HEAT_CAPACITY_RATIO * DRY_AIR_GAS_CONSTANT).sqrt() * state.temperature_k.sqrt())
}

fn validate_atmosphere(state: IsaAtmosphere) -> Result<(), AirPropertiesError> {
    if !state.temperature_k.is_finite() || state.temperature_k <= 0.0 {
        return Err(AirPropertiesError::InvalidTemperature);
    }
    if !state.pressure_pa.is_finite() || state.pressure_pa <= 0.0 {
        return Err(AirPropertiesError::InvalidPressure);
    }
    Ok(())
}
