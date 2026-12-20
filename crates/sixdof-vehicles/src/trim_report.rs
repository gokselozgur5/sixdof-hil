//! Equilibrium residuals reported by force and moment axis.

/// Invalid input to an equilibrium residual report.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TrimReportError {
    /// A supplied scalar, vector, or quaternion was not finite.
    NonFiniteInput,
    /// Mass must be strictly positive.
    NonPositiveMass,
    /// Attitude rotation rejected the supplied quaternion.
    Dynamics(sixdof_dynamics::SimError),
}

/// One body-axis residual of force or moment.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TrimAxis {
    ForceX,
    ForceY,
    ForceZ,
    MomentX,
    MomentY,
    MomentZ,
}

impl TrimAxis {
    /// Returns the physical unit of this axis.
    pub fn unit(self) -> &'static str {
        match self {
            Self::ForceX | Self::ForceY | Self::ForceZ => "N",
            Self::MomentX | Self::MomentY | Self::MomentZ => "N m",
        }
    }
}

/// Force residuals in newtons and moment residuals in newton-meters.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TrimReport {
    /// Applied force plus weight, in body forward/right/down newtons.
    pub force_n: [f64; 3],
    /// Applied moment about the body origin, in newton-meters.
    pub moment_n_m: [f64; 3],
}
