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

impl MassProperties {
    /// Computes the product of the body-frame inertia tensor and a vector.
    pub fn inertia_mul(&self, vector: [f64; 3]) -> Result<[f64; 3], SimError> {
        let [x, y, z] = checked_vector(vector)?;
        checked_vector(self.inertia.map(|[a, b, c]| a * x + b * y + c * z))
    }

    /// Solves the body-frame system using the checked Cholesky factor.
    pub fn inertia_solve(&self, rhs: [f64; 3]) -> Result<[f64; 3], SimError> {
        let [a, b, c] = checked_vector(rhs)?;
        let [[l00, _, _], [l10, l11, _], [l20, l21, l22]] = self.lower;
        let y0 = a / l00;
        let y1 = (b - l10 * y0) / l11;
        let y2 = (c - l20 * y0 - l21 * y1) / l22;
        let x2 = y2 / l22;
        let x1 = (y1 - l21 * x2) / l11;
        let x0 = (y0 - l10 * x1 - l20 * x2) / l00;
        checked_vector([x0, x1, x2])
    }
}

fn checked_vector(vector: [f64; 3]) -> Result<[f64; 3], SimError> {
    if vector.into_iter().all(f64::is_finite) {
        Ok(vector)
    } else {
        Err(SimError::NonFiniteState)
    }
}
