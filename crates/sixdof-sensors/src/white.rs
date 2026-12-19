use std::fmt;

/// An invalid configuration or sample request for IMU white noise.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum WhiteNoiseError {
    /// A density was negative or nonfinite.
    InvalidDensity,
    /// The sample interval was zero.
    ZeroInterval,
    /// A generated noise component exceeded the finite range.
    NonFiniteNoise,
}

impl fmt::Display for WhiteNoiseError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::InvalidDensity => "noise densities must be finite and nonnegative",
            Self::ZeroInterval => "sample interval must be positive",
            Self::NonFiniteNoise => "generated IMU noise must be finite",
        })
    }
}

impl std::error::Error for WhiteNoiseError {}

/// Seeded white noise for forward/right/down gyroscope and accelerometer axes.
#[derive(Clone, Debug)]
pub struct ImuWhiteNoise {
    gyro_density: [f64; 3],
    accel_density: [f64; 3],
    state: u64,
}

impl ImuWhiteNoise {
    /// Sets per-axis densities in rad/s/sqrt(Hz) and m/s²/sqrt(Hz), respectively.
    ///
    /// A zero density disables noise on that axis. Equal seeds and sampling
    /// sequences reproduce the same draws on the same platform.
    ///
    /// # Errors
    ///
    /// Rejects negative or nonfinite densities.
    pub fn new(
        seed: u64,
        gyro_density: [f64; 3],
        accel_density: [f64; 3],
    ) -> Result<Self, WhiteNoiseError> {
        if gyro_density
            .into_iter()
            .chain(accel_density)
            .any(|density| !density.is_finite() || density < 0.0)
        {
            return Err(WhiteNoiseError::InvalidDensity);
        }

        Ok(Self {
            gyro_density,
            accel_density,
            state: seed,
        })
    }
}
