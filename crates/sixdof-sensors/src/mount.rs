use std::fmt;

use crate::IdealImuSample;

/// A mounting transform or sample that cannot be expressed in the sensor frame.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MountError {
    /// A matrix entry, reading or result was not finite.
    NonFinite,
    /// The matrix is not a proper rotation.
    NotRigid,
}

impl fmt::Display for MountError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::NonFinite => "mounting transform and IMU readings must be finite",
            Self::NotRigid => "mounting transform must be a proper rotation",
        })
    }
}

impl std::error::Error for MountError {}

/// Expresses a body-axis sample in the axes of a rotated sensor.
///
/// Each row of `sensor_from_body` is one sensor axis written in body axes, so
/// each output vector is the matrix times the body vector. The fields of the
/// returned sample are therefore in sensor axes, not body axes. No lever arm
/// is applied.
///
/// # Errors
///
/// Returns [MountError::NonFinite] for non-finite inputs or results, and
/// [MountError::NotRigid] when an element of `R * R^T` differs from the
/// identity by more than 1e-9 or the determinant is not positive.
pub fn imu_in_mount_frame(
    body: IdealImuSample,
    sensor_from_body: [[f64; 3]; 3],
) -> Result<IdealImuSample, MountError> {
    check_rigid(sensor_from_body)?;
    let rotate = |v: [f64; 3]| {
        sensor_from_body.map(|row| {
            // Skipping zero terms keeps the sign of a negative zero reading.
            let terms = row.into_iter().zip(v).filter(|&(r, _)| r != 0.0);
            terms
                .map(|(r, x)| r * x)
                .reduce(|a, b| a + b)
                .unwrap_or(0.0)
        })
    };
    let angular_rate_b = rotate(body.angular_rate_b);
    let specific_force_b = rotate(body.specific_force_b);
    let mut results = angular_rate_b.into_iter().chain(specific_force_b);
    if !results.all(f64::is_finite) {
        return Err(MountError::NonFinite);
    }
    Ok(IdealImuSample {
        angular_rate_b,
        specific_force_b,
    })
}

fn check_rigid(matrix: [[f64; 3]; 3]) -> Result<(), MountError> {
    if !matrix.iter().flatten().all(|entry| entry.is_finite()) {
        return Err(MountError::NonFinite);
    }
    let dot = |a: [f64; 3], b: [f64; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    let orthonormal = (0..3).all(|i| {
        (0..3).all(|j| {
            let identity = if i == j { 1.0 } else { 0.0 };
            (dot(matrix[i], matrix[j]) - identity).abs() <= 1e-9
        })
    });
    let [x, y, z] = matrix;
    let y_cross_z = [
        y[1] * z[2] - y[2] * z[1],
        y[2] * z[0] - y[0] * z[2],
        y[0] * z[1] - y[1] * z[0],
    ];
    if !orthonormal || dot(x, y_cross_z) <= 0.0 {
        return Err(MountError::NotRigid);
    }
    Ok(())
}
