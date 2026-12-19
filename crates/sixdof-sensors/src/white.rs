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
