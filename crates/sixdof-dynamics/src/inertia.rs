use crate::SimError;
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MassProperties {
    mass: f64,
    inertia: [[f64; 3]; 3],
    lower: [[f64; 3]; 3],
}

impl MassProperties {
    /// Checks mass and factors a symmetric body-frame inertia tensor.
    pub fn new(mass: f64, inertia: [[f64; 3]; 3]) -> Result<Self, SimError> {
        if !mass.is_finite() || inertia.iter().flatten().any(|entry| !entry.is_finite()) {
            return Err(SimError::NonFiniteState);
        }
        if mass <= 0.0
            || (0..3)
                .any(|i| inertia[i][i] <= 0.0 || (0..i).any(|j| inertia[i][j] != inertia[j][i]))
        {
            return Err(SimError::NonPositiveMassOrInertia);
        }
        let mut lower = [[0.0; 3]; 3];
        for i in 0..3 {
            for j in 0..=i {
                let mut residual = inertia[i][j];
                for (left, right) in lower[i][..j].iter().zip(&lower[j][..j]) {
                    residual -= left * right;
                }
                lower[i][j] = if i == j {
                    // Reject pivots indistinguishable from zero after cancellation.
                    if !residual.is_finite() || residual / inertia[i][i] <= 8.0 * f64::EPSILON {
                        return Err(SimError::NonPositiveMassOrInertia);
                    }
                    residual.sqrt()
                } else {
                    residual / lower[j][j]
                };
            }
        }
        Ok(Self {
            mass,
            inertia,
            lower,
        })
    }
    pub fn mass(&self) -> f64 {
        self.mass
    }
}
