/// Local diagnostics for motion relative to the air.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AirflowDiagnostics {
    /// Dynamic pressure in pascals.
    pub dynamic_pressure_pa: f64,
    /// Ratio of airspeed to the local speed of sound.
    pub mach: f64,
}

/// Errors from evaluating local airflow diagnostics.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AirflowError {
    NonFiniteVelocity,
    InvalidDensity,
    InvalidSoundSpeed,
    UnrepresentableOutput,
}

impl std::fmt::Display for AirflowError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            Self::NonFiniteVelocity => "airflow relative velocity must be finite",
            Self::InvalidDensity => "airflow density must be positive and finite",
            Self::InvalidSoundSpeed => "airflow sound speed must be positive and finite",
            Self::UnrepresentableOutput => {
                "airflow diagnostics cannot be represented as finite values"
            }
        })
    }
}

impl std::error::Error for AirflowError {}

/// Compute dynamic pressure and Mach from body-relative velocity and sound
/// speed in meters per second and density in kilograms per cubic meter.
///
/// # Errors
/// Rejects nonfinite inputs, nonpositive density or sound speed, and overflow.
pub fn airflow_diagnostics(
    relative_velocity_b: [f64; 3],
    density_kg_m3: f64,
    sound_speed_m_s: f64,
) -> Result<AirflowDiagnostics, AirflowError> {
    if !relative_velocity_b.into_iter().all(f64::is_finite) {
        return Err(AirflowError::NonFiniteVelocity);
    }
    if !density_kg_m3.is_finite() || density_kg_m3 <= 0.0 {
        return Err(AirflowError::InvalidDensity);
    }
    if !sound_speed_m_s.is_finite() || sound_speed_m_s <= 0.0 {
        return Err(AirflowError::InvalidSoundSpeed);
    }
    let scale = relative_velocity_b
        .map(f64::abs)
        .into_iter()
        .fold(0.0, f64::max);
    if scale == 0.0 {
        return Ok(AirflowDiagnostics {
            dynamic_pressure_pa: 0.0,
            mach: 0.0,
        });
    }
    // Keep the normalized magnitude between one and sqrt(3). Applying
    // the physical scales first avoids forming an unrepresentable airspeed.
    let [u, v, w] = relative_velocity_b.map(|component| component / scale);
    let magnitude = (u * u + v * v + w * w).sqrt();
    let weighted_speed = (scale * density_kg_m3.sqrt()) * magnitude;
    let dynamic_pressure_pa = (0.5 * weighted_speed) * weighted_speed;
    let speed_ratio = scale / sound_speed_m_s;
    let mach = if speed_ratio < f64::MIN_POSITIVE {
        // Delay rounding to a subnormal value until after including magnitude.
        scale * (magnitude / sound_speed_m_s)
    } else {
        speed_ratio * magnitude
    };
    if !dynamic_pressure_pa.is_finite() || !mach.is_finite() {
        return Err(AirflowError::UnrepresentableOutput);
    }
    Ok(AirflowDiagnostics {
        dynamic_pressure_pa,
        mach,
    })
}
