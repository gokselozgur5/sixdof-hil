use std::fmt;

use crate::{white::standard_normal, IdealImuSample};

/// An invalid configuration or sample request for IMU bias walk.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BiasWalkError {
    /// A walk coefficient or initial deviation was negative or nonfinite.
    InvalidDensity,
    /// The elapsed interval was zero.
    ZeroInterval,
    /// An accumulated bias exceeded the finite range.
    NonFiniteBias,
}

impl fmt::Display for BiasWalkError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::InvalidDensity => "bias walk parameters must be finite and nonnegative",
            Self::ZeroInterval => "bias walk interval must be positive",
            Self::NonFiniteBias => "accumulated IMU bias must be finite",
        })
    }
}

impl std::error::Error for BiasWalkError {}

/// Seeded gyroscope and accelerometer bias in forward/right/down body axes.
#[derive(Clone, Debug)]
pub struct ImuBiasWalk {
    seed: u64,
    gyro_density: [f64; 3],
    accel_density: [f64; 3],
    gyro_state: u64,
    accel_state: u64,
    initial: IdealImuSample,
    bias: IdealImuSample,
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
        let (gyro_state, accel_state) = initial_states(seed);
        Ok(Self {
            seed,
            gyro_density,
            accel_density,
            gyro_state,
            accel_state,
            initial: ZERO_BIAS,
            bias: ZERO_BIAS,
        })
    }

    /// Draws a per-axis initial bias in rad/s and m/s² and restarts the walk.
    ///
    /// The draw has its own seed stream, so walk increments are unaffected.
    ///
    /// # Errors
    ///
    /// Rejects negative or nonfinite deviations and nonfinite drawn biases.
    pub fn with_initial_bias(
        mut self,
        gyro_std: [f64; 3],
        accel_std: [f64; 3],
    ) -> Result<Self, BiasWalkError> {
        let mut deviations = gyro_std.into_iter().chain(accel_std);
        if deviations.any(|d| !d.is_finite() || d < 0.0) {
            return Err(BiasWalkError::InvalidDensity);
        }
        // The remaining quarter-period offset, unused by noise and walk.
        let mut state = self.seed.wrapping_add(3 << 62);
        let mut draw = |std| standard_normal(&mut state) * std;
        let initial = IdealImuSample {
            angular_rate_b: gyro_std.map(&mut draw),
            specific_force_b: accel_std.map(draw),
        };
        if !is_finite(initial) {
            return Err(BiasWalkError::NonFiniteBias);
        }
        self.initial = initial;
        self.reset();
        Ok(self)
    }

    /// Restores the initial bias and rewinds both streams to replay the original seed.
    ///
    /// Reusing the same intervals reproduces the samples on the same platform.
    pub fn reset(&mut self) {
        (self.gyro_state, self.accel_state) = initial_states(self.seed);
        self.bias = self.initial;
    }

    /// Advances and returns the accumulated additive bias.
    ///
    /// The caller supplies elapsed simulation time in integer nanoseconds.
    ///
    /// # Errors
    ///
    /// A zero interval or nonfinite bias leaves both streams and biases unchanged.
    pub fn sample(&mut self, interval_ns: u64) -> Result<IdealImuSample, BiasWalkError> {
        if interval_ns == 0 {
            return Err(BiasWalkError::ZeroInterval);
        }

        let root_seconds = (interval_ns as f64 * 1e-9).sqrt();
        let (mut gyro_state, mut accel_state) = (self.gyro_state, self.accel_state);
        let advance = |state: &mut u64, density: [f64; 3], bias: [f64; 3]| {
            std::array::from_fn(|axis| {
                bias[axis] + (standard_normal(state) * root_seconds) * density[axis]
            })
        };
        let angular_rate_b = advance(&mut gyro_state, self.gyro_density, self.bias.angular_rate_b);
        let specific_force_b = advance(
            &mut accel_state,
            self.accel_density,
            self.bias.specific_force_b,
        );
        let bias = IdealImuSample {
            angular_rate_b,
            specific_force_b,
        };
        if !is_finite(bias) {
            return Err(BiasWalkError::NonFiniteBias);
        }

        self.gyro_state = gyro_state;
        self.accel_state = accel_state;
        self.bias = bias;
        Ok(self.bias)
    }
}

const ZERO_BIAS: IdealImuSample = IdealImuSample {
    angular_rate_b: [0.0; 3],
    specific_force_b: [0.0; 3],
};

fn is_finite(sample: IdealImuSample) -> bool {
    let axes = sample.angular_rate_b.into_iter();
    axes.chain(sample.specific_force_b).all(f64::is_finite)
}

fn initial_states(seed: u64) -> (u64, u64) {
    // Start at distinct quarter-period offsets from the white noise stream.
    (seed.wrapping_add(1 << 62), seed.wrapping_add(1 << 63))
}
