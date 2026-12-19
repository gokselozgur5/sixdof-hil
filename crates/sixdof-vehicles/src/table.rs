use crate::WingCoefficients;
use std::f64::consts::{FRAC_PI_2, PI};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TableError {
    InvalidBounds,
    NonFiniteCoefficient,
}

/// A bilinear coefficient grid with knots at negative limit, zero, and positive
/// limit on each axis. Rows are attack and columns are sideslip, in radians.
#[derive(Clone, Debug, PartialEq)]
pub struct WingTable {
    limits: [f64; 2],
    grid: [[WingCoefficients; 3]; 3],
}

impl WingTable {
    /// Rejects nonpositive or nonphysical limits and nonfinite coefficients.
    pub fn new(limits: [f64; 2], grid: [[WingCoefficients; 3]; 3]) -> Result<Self, TableError> {
        let [alpha, beta] = limits;
        if !(alpha > 0.0 && alpha <= PI && beta > 0.0 && beta <= FRAC_PI_2) {
            return Err(TableError::InvalidBounds);
        }
        if !grid.into_iter().flatten().all(WingCoefficients::is_finite) {
            return Err(TableError::NonFiniteCoefficient);
        }
        Ok(Self { limits, grid })
    }

    /// Returns the angular limits and the original coefficient knots.
    pub fn knots(&self) -> ([f64; 2], &[[WingCoefficients; 3]; 3]) {
        (self.limits, &self.grid)
    }
}
