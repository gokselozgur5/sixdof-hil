use crate::{FaultClock, ObservationRule};
use sixdof_dynamics::{SimClock, SimError};

/// A scalar reading with the clock at which it was sampled.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TimedReading<T> {
    pub value: T,
    pub clock: SimClock,
}

/// Holds the most recent delivered reading during enabled intervals.
#[derive(Debug)]
pub struct SensorReplay<'a> {
    script: FaultClock<'a, bool>,
    last_reading: Option<TimedReading<f64>>,
    last_tick: Option<u64>,
}

impl<'a> SensorReplay<'a> {
    pub fn new(rules: &'a [ObservationRule<bool>]) -> Self {
        Self {
            script: FaultClock::new(rules),
            last_reading: None,
            last_tick: None,
        }
    }

    /// A hold retains the original sample clock and returns `None` before
    /// the first reading. Invalid input leaves the replay state unchanged.
    pub fn observe(
        &mut self,
        clock: SimClock,
        value: f64,
    ) -> Result<Option<TimedReading<f64>>, SimError> {
        if self.last_tick.is_some_and(|last| clock.tick <= last) {
            return Err(SimError::OutOfOrderTick);
        }
        if !value.is_finite() {
            return Err(SimError::NonFiniteState);
        }
        if !self.script.observe(clock, &false) {
            self.last_reading = Some(TimedReading { value, clock });
        }
        self.last_tick = Some(clock.tick);
        Ok(self.last_reading)
    }
}
