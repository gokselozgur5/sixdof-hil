use std::fmt;

/// Errors from applying deterministic IMU calibration.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ImuCalibrationError {
    NonFiniteCoefficient,
    NonFiniteInput,
    NonFiniteOutput,
}

impl fmt::Display for ImuCalibrationError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::NonFiniteCoefficient => "IMU calibration coefficients and offsets must be finite",
            Self::NonFiniteInput => "IMU calibration input must be finite",
            Self::NonFiniteOutput => "IMU calibration produced a nonfinite output",
        })
    }
}

impl std::error::Error for ImuCalibrationError {}

/// Affine calibration error for one three-axis sensor.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AxisCalibration {
    /// Dimensionless matrix mapping ideal body axes to measured body axes.
    /// Rows are output axes and columns are input axes in forward/right/down
    /// order. Diagonal entries are scale factors, with 1 denoting unity.
    /// Off-diagonal entries are cross-axis coupling coefficients.
    pub matrix: [[f64; 3]; 3],
    /// Offset in the reading's units, added after the matrix product.
    pub offset: [f64; 3],
}

impl AxisCalibration {
    pub const IDENTITY: Self = Self {
        matrix: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
        offset: [0.0; 3],
    };

    /// Computes `matrix * ideal + offset` in the input reading's units.
    ///
    /// # Errors
    /// Rejects nonfinite coefficients, inputs, and arithmetic results.
    pub fn apply(self, ideal: [f64; 3]) -> Result<[f64; 3], ImuCalibrationError> {
        let mut coefficients = self.matrix.into_iter().flatten().chain(self.offset);
        if !coefficients.all(f64::is_finite) {
            return Err(ImuCalibrationError::NonFiniteCoefficient);
        }
        if !ideal.into_iter().all(f64::is_finite) {
            return Err(ImuCalibrationError::NonFiniteInput);
        }
        let measured = std::array::from_fn(|i| {
            let [x, y, z] = self.matrix[i];
            x * ideal[0] + y * ideal[1] + z * ideal[2] + self.offset[i]
        });
        if !measured.into_iter().all(f64::is_finite) {
            return Err(ImuCalibrationError::NonFiniteOutput);
        }
        Ok(measured)
    }
}
