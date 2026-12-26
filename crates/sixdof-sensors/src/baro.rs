use sixdof_dynamics::SimError;
use sixdof_env::isa_atmosphere;
use std::fmt;

// Inclusive upper bound of the atmosphere model, in geopotential meters.
const MAX_ALTITUDE_M: f64 = 84_852.0;

pub(crate) struct PressureLag {
    pressure_pa: f64,
    response_time_s: f64,
}

impl PressureLag {
    pub(crate) fn new(pressure_pa: f64, response_time_s: f64) -> Result<Self, SimError> {
        if !response_time_s.is_finite() || response_time_s <= 0.0 {
            return Err(SimError::InvalidStepSize);
        }
        if !pressure_pa.is_finite() || pressure_pa <= 0.0 {
            return Err(SimError::NonFiniteState);
        }
        Ok(Self {
            pressure_pa,
            response_time_s,
        })
    }

    pub(crate) fn advance(&mut self, target_pa: f64, elapsed_ns: u64) -> f64 {
        let previous = self.pressure_pa;
        let exponent = -(elapsed_ns as f64 * 1e-9) / self.response_time_s;
        let fraction = -exponent.exp_m1();
        self.pressure_pa = fraction.mul_add(target_pa - previous, previous);
        self.pressure_pa
    }
}

/// Errors from simulating barometric pressure or deriving altitude.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BarometerError {
    /// Geopotential altitude must be finite and within the ISA model's range.
    InvalidAltitude,
    InvalidPressure,
    InvalidReferencePressure,
    PressureOutOfRange,
}

impl fmt::Display for BarometerError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::InvalidAltitude => "altitude must be finite and within the ISA model range",
            Self::InvalidPressure => "pressure must be finite and positive",
            Self::InvalidReferencePressure => "reference pressure must be finite and positive",
            Self::PressureOutOfRange => "pressure is outside the range of the scaled ISA curve",
        })
    }
}

impl std::error::Error for BarometerError {}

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

/// Convert static pressure in pascals to geopotential meters (0 to 84,852).
/// For a nonstandard sea-level reference in pascals, the curve evaluates
/// `(ISA pressure / ISA sea-level pressure) * reference_pa`. The standard
/// reference uses the model pressure directly. The inverse returns the
/// exact endpoint altitudes for their corresponding endpoint pressures.
///
/// Subnormal reference pressures can round several altitudes to the same
/// pressure or round the upper-altitude endpoint pressure to zero.
///
/// # Errors
/// Rejects nonpositive or nonfinite pressures and readings outside the
/// inclusive range of the scaled ISA curve.
pub fn pressure_altitude(pressure_pa: f64, reference_pa: f64) -> Result<f64, BarometerError> {
    if !pressure_pa.is_finite() || pressure_pa <= 0.0 {
        return Err(BarometerError::InvalidPressure);
    }
    if !reference_pa.is_finite() || reference_pa <= 0.0 {
        return Err(BarometerError::InvalidReferencePressure);
    }
    let standard_pa = simulated_pressure(0.0)?;
    let pressure_at = |altitude_m| {
        simulated_pressure(altitude_m).map(|isa_pa| {
            if reference_pa == standard_pa {
                isa_pa
            } else {
                (isa_pa / standard_pa) * reference_pa
            }
        })
    };
    let minimum_pa = pressure_at(MAX_ALTITUDE_M)?;
    if !(minimum_pa..=reference_pa).contains(&pressure_pa) {
        return Err(BarometerError::PressureOutOfRange);
    }
    if pressure_pa == reference_pa {
        return Ok(0.0);
    }
    if pressure_pa == minimum_pa {
        return Ok(MAX_ALTITUDE_M);
    }
    let (mut low_m, mut high_m) = (0.0, MAX_ALTITUDE_M);
    while high_m - low_m > 1e-6 {
        let mid_m = (low_m + high_m) * 0.5;
        if pressure_at(mid_m)? > pressure_pa {
            low_m = mid_m;
        } else {
            high_m = mid_m;
        }
    }
    Ok((low_m + high_m) * 0.5)
}
