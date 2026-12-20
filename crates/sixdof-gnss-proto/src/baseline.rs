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

fn finite_position(position_ned_m: [f64; 3]) -> bool {
    position_ned_m.into_iter().all(f64::is_finite)
}

/// Form a baseline from two antenna observations at one simulation epoch.
///
/// Missing fixes and mismatched measurement times are rejected. Positions are
/// not interpolated, held, or extrapolated from another epoch.
pub fn observe_baseline(
    primary: AntennaObservation,
    secondary: AntennaObservation,
) -> Result<BaselineObservation, BaselineError> {
    if !primary.fix_ok || !secondary.fix_ok {
        return Err(BaselineError::MissingFix);
    }
    if primary.measurement_ns != secondary.measurement_ns {
        return Err(BaselineError::EpochMismatch);
    }
    if !finite_position(primary.position_ned_m) || !finite_position(secondary.position_ned_m) {
        return Err(BaselineError::NonFinitePosition);
    }

    let vector_ned_m = [
        secondary.position_ned_m[0] - primary.position_ned_m[0],
        secondary.position_ned_m[1] - primary.position_ned_m[1],
        secondary.position_ned_m[2] - primary.position_ned_m[2],
    ];
    let length_m = (vector_ned_m[0] * vector_ned_m[0]
        + vector_ned_m[1] * vector_ned_m[1]
        + vector_ned_m[2] * vector_ned_m[2])
        .sqrt();
    if !finite_position(vector_ned_m) || !length_m.is_finite() {
        return Err(BaselineError::NonFinitePosition);
    }

    Ok(BaselineObservation {
        vector_ned_m,
        length_m,
        measurement_ns: primary.measurement_ns,
    })
}
