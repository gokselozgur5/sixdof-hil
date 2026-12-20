//! Dual-antenna baseline observations on the simulation clock.

/// One antenna sample at a simulation measurement epoch.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AntennaObservation {
    /// Local north, east and down position in meters.
    pub position_ned_m: [f64; 3],
    /// Simulation time when the sample was measured.
    pub measurement_ns: u64,
    /// The receiver reports a usable position fix.
    pub fix_ok: bool,
}

/// Relative baseline recovered from two simultaneous antenna fixes.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BaselineObservation {
    /// Secondary minus primary position in local NED meters.
    pub vector_ned_m: [f64; 3],
    /// Euclidean length of the baseline in meters.
    pub length_m: f64,
    /// Shared measurement epoch of both antennas.
    pub measurement_ns: u64,
}

/// A dual-antenna pair that cannot form a baseline.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BaselineError {
    /// At least one antenna has no usable fix.
    MissingFix,
    /// The two antennas were measured at different epochs.
    EpochMismatch,
    /// A position or the recovered baseline is not finite.
    NonFinitePosition,
}

impl std::fmt::Display for BaselineError {
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        formatter.write_str(match self {
            Self::MissingFix => "dual-antenna observation is missing a fix",
            Self::EpochMismatch => "dual-antenna measurement epochs do not match",
            Self::NonFinitePosition => "dual-antenna position is not finite",
        })
    }
}

impl std::error::Error for BaselineError {}
