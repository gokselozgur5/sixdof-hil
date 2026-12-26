use crate::WingCoefficients;
use std::f64::consts::{FRAC_PI_2, PI};
use std::fmt;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TableError {
    InvalidBounds,
    NonFiniteCoefficient,
    AngleOutOfRange,
    InvalidKnot([usize; 2]),
    DuplicateKnot([usize; 2]),
    MissingKnot([usize; 2]),
}

impl fmt::Display for TableError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidBounds => f.write_str("table angle limits are out of bounds"),
            Self::NonFiniteCoefficient => f.write_str("table coefficient is not finite"),
            Self::AngleOutOfRange => f.write_str("angle is outside the table limits"),
            Self::InvalidKnot([i, j]) => write!(f, "knot [{i}, {j}] is outside the grid"),
            Self::DuplicateKnot([i, j]) => write!(f, "knot [{i}, {j}] is given more than once"),
            Self::MissingKnot([i, j]) => write!(f, "knot [{i}, {j}] is missing"),
        }
    }
}

impl std::error::Error for TableError {}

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

    /// Builds a grid from unordered entries with zero-based attack and sideslip
    /// indices. Each of the nine knots must occur exactly once.
    pub fn from_entries(
        limits: [f64; 2],
        entries: &[([usize; 2], WingCoefficients)],
    ) -> Result<Self, TableError> {
        let zero = WingCoefficients {
            force_b: [0.0; 3],
            moment_b: [0.0; 3],
        };
        let mut grid = [[zero; 3]; 3];
        let mut present = [[false; 3]; 3];
        for &(index @ [i, j], coefficients) in entries {
            let Some(seen) = present.get_mut(i).and_then(|row| row.get_mut(j)) else {
                return Err(TableError::InvalidKnot(index));
            };
            if *seen {
                return Err(TableError::DuplicateKnot(index));
            }
            *seen = true;
            grid[i][j] = coefficients;
        }
        for (i, row) in present.iter().enumerate() {
            if let Some(j) = row.iter().position(|seen| !seen) {
                return Err(TableError::MissingKnot([i, j]));
            }
        }
        Self::new(limits, grid)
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
