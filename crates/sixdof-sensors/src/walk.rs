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
