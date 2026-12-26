use crate::{TableError, WingCoefficients, WingTable};
use std::fmt;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum StallError {
    InvalidInterval,
    InsufficientAttackCoverage,
}

impl fmt::Display for StallError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidInterval => {
                f.write_str("stall interval must be finite, nonnegative and increasing")
            }
            Self::InsufficientAttackCoverage => {
                f.write_str("tables do not reach the end of the stall interval")
            }
        }
    }
}

impl std::error::Error for StallError {}

/// Pre-stall and post-stall tables with a shared sideslip domain.
#[derive(Clone, Debug, PartialEq)]
pub struct StallBlend {
    pre: WingTable,
    post: WingTable,
    interval_rad: [f64; 2],
}

impl StallBlend {
    /// Sets the start and end magnitudes of attack in radians.
    /// The width must be strictly positive. Both tables must reach the end.
    pub fn new(
        pre: WingTable,
        post: WingTable,
        interval_rad: [f64; 2],
    ) -> Result<Self, StallError> {
        let [start, end] = interval_rad;
        if !(start >= 0.0 && start < end && end.is_finite()) {
            return Err(StallError::InvalidInterval);
        }
        if end > pre.knots().0[0].min(post.knots().0[0]) {
            return Err(StallError::InsufficientAttackCoverage);
        }
        Ok(Self {
            pre,
            post,
            interval_rad,
        })
    }

    /// Evaluates signed attack and sideslip in radians. At both signs of
    /// the start magnitude, the pre-stall table applies. At both signs of
    /// the end magnitude, the post-stall table applies. Between them, a
    /// dimensionless weight varies linearly from zero to one.
    pub fn evaluate(&self, alpha_rad: f64, beta_rad: f64) -> Result<WingCoefficients, TableError> {
        let [start, end] = self.interval_rad;
        let beta_limit = self.pre.knots().0[1].min(self.post.knots().0[1]);
        if !(0.0..=beta_limit).contains(&beta_rad.abs()) {
            return Err(TableError::AngleOutOfRange);
        }
        let attack = alpha_rad.abs();
        if attack <= start {
            return self.pre.evaluate(alpha_rad, beta_rad);
        }
        if attack >= end {
            return self.post.evaluate(alpha_rad, beta_rad);
        }
        let pre = self.pre.evaluate(alpha_rad, beta_rad)?;
        let post = self.post.evaluate(alpha_rad, beta_rad)?;
        Ok(pre.interpolate(post, (attack - start) / (end - start)))
    }
}
