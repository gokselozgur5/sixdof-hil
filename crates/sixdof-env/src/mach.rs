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
    let speed = relative_velocity_b.into_iter().fold(0.0_f64, f64::hypot);
    let dynamic_pressure_pa = ((0.5 * speed) * density_kg_m3) * speed;
    let mach = speed / sound_speed_m_s;
    if !dynamic_pressure_pa.is_finite() || !mach.is_finite() {
        return Err(AirflowError::UnrepresentableOutput);
    }
    Ok(AirflowDiagnostics {
        dynamic_pressure_pa,
        mach,
    })
}
