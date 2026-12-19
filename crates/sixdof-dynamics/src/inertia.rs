use crate::SimError;
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MassProperties {
    mass: f64,
    inertia: [[f64; 3]; 3],
    scales: [f64; 3],
    lower: [[f64; 3]; 3],
}

impl MassProperties {
    /// Checks mass and factors a symmetric body-frame inertia tensor.
    ///
    /// Rejects tensors whose normalized determinant is too close to zero
    /// to resolve positive definiteness reliably in floating point.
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
        let scales = [
            inertia[0][0].sqrt(),
            inertia[1][1].sqrt(),
            inertia[2][2].sqrt(),
        ];
        let correlation = |i: usize, j: usize| {
            // Divide by the larger root first to limit intermediate magnitude.
            inertia[i][j] / scales[i].max(scales[j]) / scales[i].min(scales[j])
        };
        let (a, b, c) = (correlation(1, 0), correlation(2, 0), correlation(2, 1));
        if [a, b, c].into_iter().any(|entry| entry.abs() >= 1.0) {
            return Err(SimError::NonPositiveMassOrInertia);
        }
        // With unit diagonals and bounded entries, this allows for roundoff
        // in both the normalization and the determinant expansion.
        let determinant = 1.0 - a * a - b * b - c * c + 2.0 * a * b * c;
        if determinant <= 16.0 * f64::EPSILON {
            return Err(SimError::NonPositiveMassOrInertia);
        }

        let normalized = [[1.0, a, b], [a, 1.0, c], [b, c, 1.0]];
        let mut lower = [[0.0; 3]; 3];
        for i in 0..3 {
            for j in 0..=i {
                let mut residual = normalized[i][j];
                for (left, right) in lower[i][..j].iter().zip(&lower[j][..j]) {
                    residual -= left * right;
                }
                lower[i][j] = if i == j {
                    if !residual.is_finite() || residual <= 0.0 {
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
            scales,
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

    /// Solves the body-frame system using the normalized Cholesky factor.
    pub fn inertia_solve(&self, rhs: [f64; 3]) -> Result<[f64; 3], SimError> {
        let [a, b, c] = checked_vector(rhs)?;
        let [d0, d1, d2] = self.scales;
        // For J = D C D, solve C (D x) = D⁻¹ rhs.
        let [a, b, c] = checked_vector([a / d0, b / d1, c / d2])?;
        let [[l00, _, _], [l10, l11, _], [l20, l21, l22]] = self.lower;
        let y0 = a / l00;
        let y1 = (b - l10 * y0) / l11;
        let y2 = (c - l20 * y0 - l21 * y1) / l22;
        let x2 = y2 / l22;
        let x1 = (y1 - l21 * x2) / l11;
        let x0 = (y0 - l10 * x1 - l20 * x2) / l00;
        checked_vector([x0 / d0, x1 / d1, x2 / d2])
    }
}

fn checked_vector(vector: [f64; 3]) -> Result<[f64; 3], SimError> {
    if vector.into_iter().all(f64::is_finite) {
        Ok(vector)
    } else {
        Err(SimError::NonFiniteState)
    }
}
