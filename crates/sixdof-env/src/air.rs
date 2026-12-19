use crate::IsaAtmosphere;

const DRY_AIR_GAS_CONSTANT: f64 = 8314.32 / 28.9644; // J/(kg K), using the ISA constants.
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

/// Derive ideal-gas density in kilograms per cubic meter from temperature in kelvins
/// and pressure in pascals.
///
/// # Errors
/// Rejects nonpositive or nonfinite inputs and unrepresentable outputs.
pub fn air_density(state: IsaAtmosphere) -> Result<f64, AirPropertiesError> {
    let IsaAtmosphere {
        temperature_k,
        pressure_pa,
    } = state;
    if !temperature_k.is_finite() || temperature_k <= 0.0 {
        return Err(AirPropertiesError::InvalidTemperature);
    }
    if !pressure_pa.is_finite() || pressure_pa <= 0.0 {
        return Err(AirPropertiesError::InvalidPressure);
    }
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
