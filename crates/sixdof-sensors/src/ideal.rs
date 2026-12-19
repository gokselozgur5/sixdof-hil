use sixdof_dynamics::{ned_to_body, RigidBody6Dof, SimError};

use crate::errors::{AxisCalibration, ImuCalibrationError};
/// Ideal gyroscope and accelerometer readings in forward/right/down body axes.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct IdealImuSample {
    /// Angular rate in radians per second.
    pub angular_rate_b: [f64; 3],
    /// Specific force in meters per second squared.
    pub specific_force_b: [f64; 3],
}

/// Computes instantaneous readings at the caller's selected simulation sample.
///
/// Supply the actual acceleration of the center of mass, including gravity,
/// and the local gravity acceleration, both in NED and in meters per second
/// squared. The derivative of body-frame velocity includes rotating-frame
/// terms and cannot be used directly as this acceleration.
///
/// # Errors
///
/// Returns [SimError::QuaternionDegenerate] for a zero quaternion and
/// [SimError::NonFiniteState] for non-finite inputs used in the computation
/// or non-finite arithmetic results.
pub fn ideal_imu(
    state: &RigidBody6Dof,
    acceleration_ned: [f64; 3],
    gravity_ned: [f64; 3],
) -> Result<IdealImuSample, SimError> {
    if !state.omega_b.into_iter().all(f64::is_finite) {
        return Err(SimError::NonFiniteState);
    }

    let specific_force_ned = std::array::from_fn(|i| acceleration_ned[i] - gravity_ned[i]);
    let specific_force_b = ned_to_body(state.quat_nb, specific_force_ned)?;
    Ok(IdealImuSample {
        angular_rate_b: state.omega_b,
        specific_force_b,
    })
}

/// Independent calibration errors for an instantaneous IMU sample.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ImuCalibration {
    /// Gyroscope calibration with offsets in radians per second.
    pub gyro: AxisCalibration,
    /// Accelerometer calibration with offsets in meters per second squared.
    pub accelerometer: AxisCalibration,
}

impl ImuCalibration {
    pub const IDENTITY: Self = Self {
        gyro: AxisCalibration::IDENTITY,
        accelerometer: AxisCalibration::IDENTITY,
    };

    /// Maps the ideal sample to simulated readings in forward/right/down axes.
    ///
    /// # Errors
    /// Rejects nonfinite coefficients, ideal readings, or computed readings.
    pub fn apply(self, ideal: IdealImuSample) -> Result<IdealImuSample, ImuCalibrationError> {
        Ok(IdealImuSample {
            angular_rate_b: self.gyro.apply(ideal.angular_rate_b)?,
            specific_force_b: self.accelerometer.apply(ideal.specific_force_b)?,
        })
    }
}
