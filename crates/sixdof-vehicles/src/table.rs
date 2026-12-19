use crate::WingCoefficients;
use std::f64::consts::{FRAC_PI_2, PI};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TableError {
    InvalidBounds,
    NonFiniteCoefficient,
    AngleOutOfRange,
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

    /// Evaluates within the closed grid bounds, rejecting angles outside them.
    pub fn evaluate(&self, alpha_rad: f64, beta_rad: f64) -> Result<WingCoefficients, TableError> {
        let [(i, a), (j, b)] =
            [alpha_rad, beta_rad].map(|angle| (usize::from(angle >= 0.0), angle));
        if !(a.abs() <= self.limits[0] && b.abs() <= self.limits[1]) {
            return Err(TableError::AngleOutOfRange);
        }
        let t = a.abs() / self.limits[0];
        let u = b.abs() / self.limits[1];
        let blend = |x: f64, y: f64, w: f64| x * (1.0 - w) + y * w;
        let interpolate = |component: fn(WingCoefficients) -> [f64; 3]| {
            let value = |r: usize, c: usize| component(self.grid[r][c]);
            let [p, q, r, s] = [
                value(1, 1),
                value(1, 2 * j),
                value(2 * i, 1),
                value(2 * i, 2 * j),
            ];
            std::array::from_fn(|k| blend(blend(p[k], q[k], u), blend(r[k], s[k], u), t))
        };
        Ok(WingCoefficients {
            force_b: interpolate(|c| c.force_b),
            moment_b: interpolate(|c| c.moment_b),
        })
    }
}
