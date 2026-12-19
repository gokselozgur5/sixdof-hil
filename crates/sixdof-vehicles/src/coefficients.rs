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

    pub(crate) fn interpolate(self, other: Self, weight: f64) -> Self {
        let blend = |left: [f64; 3], right: [f64; 3]| {
            std::array::from_fn(|i| {
                let (a, b) = (left[i], right[i]);
                (a * (1.0 - weight) + b * weight).clamp(a.min(b), a.max(b))
            })
        };
        Self {
            force_b: blend(self.force_b, other.force_b),
            moment_b: blend(self.moment_b, other.moment_b),
        }
    }
}
