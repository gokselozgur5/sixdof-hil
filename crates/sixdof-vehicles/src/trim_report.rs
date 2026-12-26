//! Equilibrium residuals reported by force and moment axis.

use sixdof_dynamics::{ned_to_body, RigidBody6Dof, Wrench};
use std::fmt;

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

impl fmt::Display for TrimReportError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::NonFiniteInput => f.write_str("trim report value is not finite"),
            Self::NonPositiveMass => f.write_str("mass must be strictly positive"),
            Self::Dynamics(error) => write!(f, "attitude rotation failed: {error}"),
        }
    }
}

impl std::error::Error for TrimReportError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Dynamics(error) => Some(error),
            Self::NonFiniteInput | Self::NonPositiveMass => None,
        }
    }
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

impl TrimReport {
    /// Reports static force and moment imbalance at the body origin.
    ///
    /// Gravity is a NED acceleration in m/s^2. Weight is added to the applied
    /// force after rotation into body axes. The mass center is the origin.
    ///
    /// # Errors
    /// Rejects nonfinite inputs, nonpositive mass, and invalid attitude.
    pub fn evaluate(
        state: &RigidBody6Dof,
        mass_kg: f64,
        wrench: Wrench,
        gravity_ned: [f64; 3],
    ) -> Result<Self, TrimReportError> {
        let mut inputs = state
            .pos_ned
            .into_iter()
            .chain(state.vel_b)
            .chain(state.quat_nb)
            .chain(state.omega_b)
            .chain(wrench.force_b)
            .chain(wrench.torque_b)
            .chain(gravity_ned)
            .chain([mass_kg]);
        if !inputs.all(f64::is_finite) {
            return Err(TrimReportError::NonFiniteInput);
        }
        if mass_kg <= 0.0 {
            return Err(TrimReportError::NonPositiveMass);
        }
        let gravity_b =
            ned_to_body(state.quat_nb, gravity_ned).map_err(TrimReportError::Dynamics)?;
        let force_n = std::array::from_fn(|i| wrench.force_b[i] + mass_kg * gravity_b[i]);
        let moment_n_m = wrench.torque_b;
        if !force_n.into_iter().chain(moment_n_m).all(f64::is_finite) {
            return Err(TrimReportError::NonFiniteInput);
        }
        Ok(Self {
            force_n,
            moment_n_m,
        })
    }

    /// Returns the signed residual with the largest magnitude.
    ///
    /// Ties keep the first axis in force then moment order. The third value
    /// is the physical unit of that axis.
    pub fn largest_component(&self) -> (TrimAxis, f64, &'static str) {
        let axes = [
            (TrimAxis::ForceX, self.force_n[0]),
            (TrimAxis::ForceY, self.force_n[1]),
            (TrimAxis::ForceZ, self.force_n[2]),
            (TrimAxis::MomentX, self.moment_n_m[0]),
            (TrimAxis::MomentY, self.moment_n_m[1]),
            (TrimAxis::MomentZ, self.moment_n_m[2]),
        ];
        let mut best = axes[0];
        for candidate in axes.into_iter().skip(1) {
            if candidate.1.abs() > best.1.abs() {
                best = candidate;
            }
        }
        (best.0, best.1, best.0.unit())
    }
}
