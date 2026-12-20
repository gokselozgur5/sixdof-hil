//! Rotate ECEF velocities and covariances into a fixed local NED frame.

use crate::{LocalNed, NedError};

/// Errors from transforming velocities or covariances into local NED.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LocalVectorError {
    /// An input is NaN or infinite.
    NonFiniteInput,
    /// A transformed component is not finite.
    UnrepresentableOutput,
}

fn map_ned_error(error: NedError) -> LocalVectorError {
    match error {
        NedError::NonFiniteInput => LocalVectorError::NonFiniteInput,
        NedError::InvalidLatitude | NedError::UnrepresentableOutput => {
            LocalVectorError::UnrepresentableOutput
        }
    }
}

fn ned_axes_in_ecef(frame: &LocalNed) -> Result<[[f64; 3]; 3], LocalVectorError> {
    let origin = frame.ned_to_ecef([0.0, 0.0, 0.0]).map_err(map_ned_error)?;
    let units = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    let mut axes = [[0.0; 3]; 3];
    for (axis, unit) in axes.iter_mut().zip(units) {
        let tip = frame.ned_to_ecef(unit).map_err(map_ned_error)?;
        *axis = [tip[0] - origin[0], tip[1] - origin[1], tip[2] - origin[2]];
        if !axis.iter().copied().all(f64::is_finite) {
            return Err(LocalVectorError::UnrepresentableOutput);
        }
    }
    Ok(axes)
}

fn rotate_vector(axes: [[f64; 3]; 3], vector: [f64; 3]) -> [f64; 3] {
    axes.map(|axis| axis[0] * vector[0] + axis[1] * vector[1] + axis[2] * vector[2])
}

/// Express an ECEF velocity in meters per second in the local NED frame.
///
/// The transform rotates the vector and does not subtract the origin.
///
/// # Errors
/// Rejects nonfinite inputs and unrepresentable results.
pub fn ecef_velocity_to_ned(
    frame: &LocalNed,
    velocity_ecef_m_s: [f64; 3],
) -> Result<[f64; 3], LocalVectorError> {
    if !velocity_ecef_m_s.into_iter().all(f64::is_finite) {
        return Err(LocalVectorError::NonFiniteInput);
    }
    let velocity_ned_m_s = rotate_vector(ned_axes_in_ecef(frame)?, velocity_ecef_m_s);
    if !velocity_ned_m_s.into_iter().all(f64::is_finite) {
        return Err(LocalVectorError::UnrepresentableOutput);
    }
    Ok(velocity_ned_m_s)
}
