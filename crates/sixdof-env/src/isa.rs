use sixdof_dynamics::SimError;

use crate::air::{air_density, AirPropertiesError};

/// Standard atmosphere conditions at a geopotential altitude.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct IsaAtmosphere {
    /// Molecular-scale temperature in kelvins.
    pub temperature_k: f64,
    /// Static pressure in pascals.
    pub pressure_pa: f64,
}

// Layer ceilings (m) and lapse rates (K/m), ordered from sea level.
const LAYERS: [(f64, f64); 7] = [
    (11_000.0, -0.0065),
    (20_000.0, 0.0),
    (32_000.0, 0.001),
    (47_000.0, 0.0028),
    (51_000.0, 0.0),
    (71_000.0, -0.0028),
    (84_852.0, -0.002),
];
const MAX_ALTITUDE_M: f64 = LAYERS[LAYERS.len() - 1].0;
const HYDROSTATIC_K_PER_M: f64 = 9.80665 * 28.9644 / 8314.32;

const SEA_LEVEL: IsaAtmosphere = IsaAtmosphere {
    temperature_k: 288.15,
    pressure_pa: 101_325.0,
};

fn advance_layer(start: IsaAtmosphere, height_m: f64, lapse_k_per_m: f64) -> IsaAtmosphere {
    let temperature_k = start.temperature_k + lapse_k_per_m * height_m;
    let pressure_ratio = if lapse_k_per_m == 0.0 {
        (-HYDROSTATIC_K_PER_M * height_m / start.temperature_k).exp()
    } else {
        (temperature_k / start.temperature_k).powf(-HYDROSTATIC_K_PER_M / lapse_k_per_m)
    };
    IsaAtmosphere {
        temperature_k,
        pressure_pa: start.pressure_pa * pressure_ratio,
    }
}

/// Evaluate ISA conditions at 0–84,852 geopotential meters, inclusive.
/// Finite altitudes outside this interval return `Ok(None)`.
///
/// # Errors
/// Returns [SimError::NonFiniteState] for NaN or infinite altitude.
pub fn isa_atmosphere(altitude_m: f64) -> Result<Option<IsaAtmosphere>, SimError> {
    if !altitude_m.is_finite() {
        return Err(SimError::NonFiniteState);
    }
    if !(0.0..=MAX_ALTITUDE_M).contains(&altitude_m) {
        return Ok(None);
    }
    Ok(Some(conditions_at(altitude_m)))
}

/// Find the geopotential altitude whose ISA density matches the observed dry air.
/// Returns `Ok(None)` when density lies outside the modeled ISA interval.
///
/// # Errors
/// Returns an [AirPropertiesError] if the observed air density cannot be computed.
pub fn density_altitude(state: IsaAtmosphere) -> Result<Option<f64>, AirPropertiesError> {
    let observed = air_density(state)?;
    let mut lower_m = 0.0;
    let mut upper_m = MAX_ALTITUDE_M;
    let high_density = air_density(conditions_at(lower_m))?;
    let low_density = air_density(conditions_at(upper_m))?;
    if !(low_density..=high_density).contains(&observed) {
        return Ok(None);
    }
    if observed == high_density {
        return Ok(Some(lower_m));
    }
    if observed == low_density {
        return Ok(Some(upper_m));
    }

    // ISA density decreases across the supported layers. Forty halvings
    // reduce the initial altitude interval to less than a micrometer.
    for _ in 0..40 {
        let mid_m = f64::midpoint(lower_m, upper_m);
        if air_density(conditions_at(mid_m))? > observed {
            lower_m = mid_m;
        } else {
            upper_m = mid_m;
        }
    }
    Ok(Some(f64::midpoint(lower_m, upper_m)))
}

/// Find the geopotential altitude whose ISA static pressure matches `pressure_pa`.
/// The inclusive pressure interval corresponds to 0–84,852 geopotential meters.
/// Positive finite pressures outside the interval return `Ok(None)`.
/// A layer owns the pressure at its ceiling, which returns that ceiling exactly.
///
/// # Errors
/// Returns [AirPropertiesError::InvalidPressure] for nonpositive or nonfinite pressure.
pub fn pressure_altitude(pressure_pa: f64) -> Result<Option<f64>, AirPropertiesError> {
    if !pressure_pa.is_finite() || pressure_pa <= 0.0 {
        return Err(AirPropertiesError::InvalidPressure);
    }
    if pressure_pa > SEA_LEVEL.pressure_pa {
        return Ok(None);
    }

    let mut base_m = 0.0;
    let mut base = SEA_LEVEL;
    for (ceiling_m, lapse_k_per_m) in LAYERS {
        let ceiling = advance_layer(base, ceiling_m - base_m, lapse_k_per_m);
        if pressure_pa == ceiling.pressure_pa {
            return Ok(Some(ceiling_m));
        }
        if pressure_pa > ceiling.pressure_pa {
            let log_ratio = (pressure_pa / base.pressure_pa).ln();
            let height_m = if lapse_k_per_m == 0.0 {
                -base.temperature_k * log_ratio / HYDROSTATIC_K_PER_M
            } else {
                let exponent = -lapse_k_per_m * log_ratio / HYDROSTATIC_K_PER_M;
                base.temperature_k * exponent.exp_m1() / lapse_k_per_m
            };
            return Ok(Some((base_m + height_m).clamp(base_m, ceiling_m)));
        }
        base_m = ceiling_m;
        base = ceiling;
    }
    Ok(None)
}

fn conditions_at(altitude_m: f64) -> IsaAtmosphere {
    let mut base_m = 0.0;
    let mut conditions = SEA_LEVEL;
    for (ceiling_m, lapse_k_per_m) in LAYERS {
        let height_m = altitude_m.min(ceiling_m) - base_m;
        conditions = advance_layer(conditions, height_m, lapse_k_per_m);
        if altitude_m <= ceiling_m {
            break;
        }
        base_m = ceiling_m;
    }
    conditions
}
