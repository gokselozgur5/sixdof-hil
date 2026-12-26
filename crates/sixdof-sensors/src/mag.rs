use sixdof_dynamics::{ned_to_body, SimError};
use std::fmt;

/// Errors from synthesizing a magnetic reading.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MagnetometerError {
    Rotation(SimError),
    /// A soft-iron coefficient or hard-iron offset is nonfinite.
    NonFiniteCalibration,
    NonFiniteReading,
}

impl fmt::Display for MagnetometerError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Rotation(error) => write!(f, "magnetic field rotation failed: {error}"),
            Self::NonFiniteCalibration => {
                f.write_str("magnetometer calibration coefficients must be finite")
            }
            Self::NonFiniteReading => f.write_str("magnetometer reading is not finite"),
        }
    }
}

impl std::error::Error for MagnetometerError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Rotation(error) => Some(error),
            Self::NonFiniteCalibration | Self::NonFiniteReading => None,
        }
    }
}

/// Synthesize a magnetic reading in forward/right/down body axes.
///
/// The reference field is in north/east/down order. The Hamilton quaternion
/// `quat_nb` maps body axes to NED and has component order `[w, x, y, z]`.
/// Each row of the dimensionless soft-iron matrix produces one output axis.
/// The hard-iron offset is added after multiplication and uses the same
/// magnetic units as the reference field and the returned reading.
///
/// # Errors
/// Rejects invalid rotations, nonfinite calibration, and nonfinite readings.
pub fn magnetic_reading(
    quat_nb: [f64; 4],
    field_ned: [f64; 3],
    soft_iron: [[f64; 3]; 3],
    hard_iron: [f64; 3],
) -> Result<[f64; 3], MagnetometerError> {
    let [forward, right, down] =
        ned_to_body(quat_nb, field_ned).map_err(MagnetometerError::Rotation)?;
    if !soft_iron
        .into_iter()
        .flatten()
        .chain(hard_iron)
        .all(f64::is_finite)
    {
        return Err(MagnetometerError::NonFiniteCalibration);
    }

    let mut reading = hard_iron;
    for (component, [a, b, c]) in reading.iter_mut().zip(soft_iron) {
        *component += a * forward + b * right + c * down;
    }
    if reading.into_iter().all(f64::is_finite) {
        Ok(reading)
    } else {
        Err(MagnetometerError::NonFiniteReading)
    }
}
