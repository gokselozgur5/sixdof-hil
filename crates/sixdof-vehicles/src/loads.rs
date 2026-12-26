use crate::WingCoefficients;
use sixdof_env::AppliedLoad;
use std::fmt;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WingReference {
    pub area_m2: f64,
    pub span_m: f64,
    pub chord_m: f64,
    /// Application point relative to the body origin in forward/right/down meters.
    pub offset_b: [f64; 3],
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum WingLoadError {
    InvalidReference,
    InvalidPressure,
    NonFiniteCoefficient,
    Overflow,
}
impl fmt::Display for WingLoadError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidReference => {
                f.write_str("wing reference dimensions or offset are invalid")
            }
            Self::InvalidPressure => {
                f.write_str("dynamic pressure must be finite and not negative")
            }
            Self::NonFiniteCoefficient => f.write_str("wing coefficient is not finite"),
            Self::Overflow => f.write_str("wing load is too large to represent"),
        }
    }
}

impl std::error::Error for WingLoadError {}

impl WingReference {
    /// Scales force by pressure times area. Intrinsic roll and yaw also scale
    /// by span, and pitch by chord.
    pub fn load(self, pressure_pa: f64, c: WingCoefficients) -> Result<AppliedLoad, WingLoadError> {
        let dimensions = [self.area_m2, self.span_m, self.chord_m];
        if !dimensions.into_iter().all(|v| v.is_finite() && v > 0.0)
            || !self.offset_b.into_iter().all(f64::is_finite)
        {
            return Err(WingLoadError::InvalidReference);
        }
        if !pressure_pa.is_finite() || pressure_pa < 0.0 {
            return Err(WingLoadError::InvalidPressure);
        }
        if !c.is_finite() {
            return Err(WingLoadError::NonFiniteCoefficient);
        }
        let scale = pressure_pa * self.area_m2;
        let force_b = c.force_b.map(|v| scale * v);
        let [roll, pitch, yaw] = c.moment_b.map(|v| scale * v);
        let torque_b = [roll * self.span_m, pitch * self.chord_m, yaw * self.span_m];
        if !force_b.into_iter().chain(torque_b).all(f64::is_finite) {
            return Err(WingLoadError::Overflow);
        }
        Ok(AppliedLoad {
            offset_b: self.offset_b,
            force_b,
            torque_b,
        })
    }
}
