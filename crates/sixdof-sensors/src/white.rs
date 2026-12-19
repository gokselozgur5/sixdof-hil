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

    /// Draws additive body-axis noise with standard deviation density / sqrt(dt).
    /// The caller supplies the elapsed sample interval in integer nanoseconds.
    ///
    /// # Errors
    ///
    /// A zero interval or nonfinite output leaves the generator state unchanged.
    pub fn sample(&mut self, interval_ns: u64) -> Result<crate::IdealImuSample, WhiteNoiseError> {
        if interval_ns == 0 {
            return Err(WhiteNoiseError::ZeroInterval);
        }

        let inverse_root_seconds = (interval_ns as f64 * 1e-9).sqrt().recip();
        let mut state = self.state;
        let mut draw = |density| (standard_normal(&mut state) * inverse_root_seconds) * density;
        let angular_rate_b = self.gyro_density.map(&mut draw);
        let specific_force_b = self.accel_density.map(draw);
        if !angular_rate_b
            .into_iter()
            .chain(specific_force_b)
            .all(f64::is_finite)
        {
            return Err(WhiteNoiseError::NonFiniteNoise);
        }

        self.state = state;
        Ok(crate::IdealImuSample {
            angular_rate_b,
            specific_force_b,
        })
    }
}

pub(crate) fn standard_normal(state: &mut u64) -> f64 {
    let radius = (-2.0 * uniform(state).ln()).sqrt();
    let angle = std::f64::consts::TAU * uniform(state);
    radius * angle.cos()
}

fn uniform(state: &mut u64) -> f64 {
    // SplitMix64. Midpoints of 52-bit bins keep both endpoints excluded.
    *state = state.wrapping_add(0x9e37_79b9_7f4a_7c15);
    let mut bits = *state;
    bits = (bits ^ (bits >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
    bits = (bits ^ (bits >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
    bits ^= bits >> 31;
    ((bits >> 12) as f64 + 0.5) * (1.0 / (1_u64 << 52) as f64)
}
