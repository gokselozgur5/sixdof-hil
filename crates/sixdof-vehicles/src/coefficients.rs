/// Dimensionless aerodynamic force and intrinsic moment coefficients.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WingCoefficients {
    /// Positive along the body forward, right, and down axes, respectively.
    pub force_b: [f64; 3],
    /// Right-hand roll, pitch, and yaw about the body axes, respectively.
    pub moment_b: [f64; 3],
}

impl WingCoefficients {
    /// Checks that all six coefficients are finite.
    pub fn is_finite(self) -> bool {
        self.force_b
            .into_iter()
            .chain(self.moment_b)
            .all(f64::is_finite)
    }
}
