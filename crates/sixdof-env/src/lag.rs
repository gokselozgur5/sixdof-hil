#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LagError {
    InvalidTimeConstant,
    InvalidLimits,
    InvalidInitialPosition,
}

#[derive(Clone, Copy, Debug)]
pub struct ActuatorLag {
    position: f64,
    travel: [f64; 2],
    slew_per_second: f64,
    time_constant_s: f64,
}

impl ActuatorLag {
    pub fn new(
        position: f64,
        travel: [f64; 2],
        slew_per_second: f64,
        time_constant_s: f64,
    ) -> Result<Self, LagError> {
        let [min, max] = travel;
        if !time_constant_s.is_finite() || time_constant_s <= 0.0 {
            return Err(LagError::InvalidTimeConstant);
        }
        if !min.is_finite()
            || !max.is_finite()
            || min > max
            || !slew_per_second.is_finite()
            || slew_per_second <= 0.0
        {
            return Err(LagError::InvalidLimits);
        }
        if !(min..=max).contains(&position) {
            return Err(LagError::InvalidInitialPosition);
        }
        Ok(Self {
            position,
            travel,
            slew_per_second,
            time_constant_s,
        })
    }
}
