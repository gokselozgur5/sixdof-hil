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

impl std::fmt::Display for LocalVectorError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            Self::NonFiniteInput => "local vector inputs must be finite",
            Self::UnrepresentableOutput => "transformed component is not finite",
        })
    }
}

impl std::error::Error for LocalVectorError {}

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
    let zero = frame.ecef_to_ned(origin).map_err(map_ned_error)?;
    let units = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    let mut rotation = [[0.0; 3]; 3];
    for (column, unit) in units.into_iter().enumerate() {
        let point = [
            origin[0] + unit[0],
            origin[1] + unit[1],
            origin[2] + unit[2],
        ];
        let ned = frame.ecef_to_ned(point).map_err(map_ned_error)?;
        for row in 0..3 {
            rotation[row][column] = ned[row] - zero[row];
        }
    }
    if !rotation
        .into_iter()
        .all(|row| row.into_iter().all(f64::is_finite))
    {
        return Err(LocalVectorError::UnrepresentableOutput);
    }
    Ok(rotation)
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

fn covariance_is_finite(covariance: [[f64; 3]; 3]) -> bool {
    covariance
        .into_iter()
        .all(|row| row.into_iter().all(f64::is_finite))
}

/// Express an ECEF 3-by-3 covariance in the local NED frame.
///
/// The transform applies `R P R^T` and does not translate the covariance.
///
/// # Errors
/// Rejects nonfinite inputs and unrepresentable results.
pub fn ecef_covariance_to_ned(
    frame: &LocalNed,
    covariance_ecef: [[f64; 3]; 3],
) -> Result<[[f64; 3]; 3], LocalVectorError> {
    if !covariance_is_finite(covariance_ecef) {
        return Err(LocalVectorError::NonFiniteInput);
    }
    let axes = ned_axes_in_ecef(frame)?;
    let mut covariance_ned = [[0.0; 3]; 3];
    for (row, axis_i) in axes.into_iter().enumerate() {
        for (column, axis_j) in axes.into_iter().enumerate() {
            let projected = rotate_vector(covariance_ecef, axis_j);
            covariance_ned[row][column] =
                axis_i[0] * projected[0] + axis_i[1] * projected[1] + axis_i[2] * projected[2];
        }
    }
    if !covariance_is_finite(covariance_ned) {
        return Err(LocalVectorError::UnrepresentableOutput);
    }
    Ok(covariance_ned)
}
