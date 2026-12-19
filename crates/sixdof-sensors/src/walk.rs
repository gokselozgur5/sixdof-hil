use std::fmt;

/// An invalid configuration or sample request for IMU bias walk.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BiasWalkError {
    /// A walk coefficient was negative or nonfinite.
    InvalidDensity,
    /// The elapsed interval was zero.
    ZeroInterval,
    /// An accumulated bias exceeded the finite range.
    NonFiniteBias,
}

impl fmt::Display for BiasWalkError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::InvalidDensity => "bias walk densities must be finite and nonnegative",
            Self::ZeroInterval => "bias walk interval must be positive",
            Self::NonFiniteBias => "accumulated IMU bias must be finite",
        })
    }
}

impl std::error::Error for BiasWalkError {}

/// Seeded gyroscope and accelerometer bias in forward/right/down body axes.
#[derive(Clone, Debug)]
pub struct ImuBiasWalk {
    gyro_density: [f64; 3],
    accel_density: [f64; 3],
    gyro_state: u64,
    accel_state: u64,
    bias: crate::IdealImuSample,
}

impl ImuBiasWalk {
    /// Sets per-axis walk coefficients in (rad/s)/sqrt(s) and (m/s²)/sqrt(s).
    ///
    /// # Errors
    ///
    /// Rejects negative or nonfinite coefficients.
    pub fn new(
        seed: u64,
        gyro_density: [f64; 3],
        accel_density: [f64; 3],
    ) -> Result<Self, BiasWalkError> {
        if gyro_density
            .into_iter()
            .chain(accel_density)
            .any(|d| !d.is_finite() || d < 0.0)
        {
            return Err(BiasWalkError::InvalidDensity);
        }
        Ok(Self {
            gyro_density,
            accel_density,
            // Start at distinct quarter-period offsets of the white noise stream.
            gyro_state: seed.wrapping_add(1 << 62),
            accel_state: seed.wrapping_add(1 << 63),
            bias: crate::IdealImuSample {
                angular_rate_b: [0.0; 3],
                specific_force_b: [0.0; 3],
            },
        })
    }
}
