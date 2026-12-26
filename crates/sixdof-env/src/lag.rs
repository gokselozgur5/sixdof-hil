/// Errors configuring or advancing an actuator.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LagError {
    InvalidTimeConstant,
    InvalidLimits,
    InvalidInitialPosition,
    /// The command is not finite.
    NonFiniteCommand,
}

impl std::fmt::Display for LagError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            Self::InvalidTimeConstant => "actuator time constant must be positive and finite",
            Self::InvalidLimits => {
                "actuator travel must be ordered and finite with a positive finite slew"
            }
            Self::InvalidInitialPosition => {
                "actuator initial position must be within travel bounds"
            }
            Self::NonFiniteCommand => "actuator command must be finite",
        })
    }
}

impl std::error::Error for LagError {}

/// Scalar first-order actuator with bounded travel and symmetric slew.
#[derive(Clone, Copy, Debug)]
pub struct ActuatorLag {
    position: f64,
    travel: [f64; 2],
    slew_per_second: f64,
    time_constant_s: f64,
    fall_time_constant_s: f64,
}

impl ActuatorLag {
    /// Configures inclusive travel bounds, slew in position units per second,
    /// and a time constant in seconds. The initial position must be in bounds.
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
            fall_time_constant_s: time_constant_s,
        })
    }

    /// Like [ActuatorLag::new], with separate time constants in seconds.
    ///
    /// Rising means movement toward a larger position and falling toward a
    /// smaller one, judged per step from the current position to the clamped
    /// command. The sign of the position itself does not matter.
    pub fn with_rise_fall(
        position: f64,
        travel: [f64; 2],
        slew_per_second: f64,
        rise_time_constant_s: f64,
        fall_time_constant_s: f64,
    ) -> Result<Self, LagError> {
        if !fall_time_constant_s.is_finite() || fall_time_constant_s <= 0.0 {
            return Err(LagError::InvalidTimeConstant);
        }
        Ok(Self {
            fall_time_constant_s,
            ..Self::new(position, travel, slew_per_second, rise_time_constant_s)?
        })
    }

    /// Returns the current actuator position.
    pub fn position(&self) -> f64 {
        self.position
    }

    /// Advances by the supplied elapsed nanoseconds and returns the new position.
    ///
    /// The command is held constant and clamped to the travel bounds. The
    /// exponential step is limited to the allowed slew times the elapsed time.
    /// A zero duration leaves the position unchanged. A non-finite command
    /// returns [LagError::NonFiniteCommand] without changing the position.
    pub fn step(&mut self, command: f64, dt_ns: u64) -> Result<f64, LagError> {
        if !command.is_finite() {
            return Err(LagError::NonFiniteCommand);
        }
        if dt_ns == 0 {
            return Ok(self.position);
        }

        let [min, max] = self.travel;
        let target = command.clamp(min, max);
        let position = self.position;
        let dt_s = dt_ns as f64 * 1e-9;
        let time_constant_s = if target < position {
            self.fall_time_constant_s
        } else {
            self.time_constant_s
        };
        let exponent = -dt_s / time_constant_s;
        let fraction = -exponent.exp_m1();
        let gap = target - position;
        let response = if fraction <= 0.5 {
            let movement = if gap.is_finite() {
                fraction * gap
            } else {
                // Scale before subtracting to keep the movement finite.
                fraction * target - fraction * position
            };
            position + movement
        } else {
            exponent.exp() * position + fraction * target
        };

        let travel = self.slew_per_second * dt_s;
        let lower = target.min(position).max(position - travel);
        let upper = target.max(position).min(position + travel);
        self.position = response.clamp(lower, upper);
        Ok(self.position)
    }
}
