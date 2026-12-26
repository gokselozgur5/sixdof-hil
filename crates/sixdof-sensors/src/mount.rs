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
/// Returns [MountError::NonFinite] for non-finite inputs or results.
pub fn imu_in_mount_frame(
    body: IdealImuSample,
    sensor_from_body: [[f64; 3]; 3],
) -> Result<IdealImuSample, MountError> {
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
