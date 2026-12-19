use crate::{FaultClock, ObservationRule};
use sixdof_dynamics::{SimClock, SimError};

/// A scalar reading with the clock at which it was sampled.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TimedReading {
    pub value: f64,
    pub clock: SimClock,
}

/// How an active interval changes a scalar observation.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum SensorFault {
    /// Holds the last delivered reading, including its sample clock.
    Freeze,
    /// Adds an offset to the current sample and retains its current clock.
    Bias(f64),
}

/// Replays scalar observations in strictly increasing tick order.
#[derive(Debug)]
pub struct SensorReplay<'a> {
    script: FaultClock<'a, SensorFault>,
    last_reading: Option<TimedReading>,
    last_tick: Option<u64>,
}

impl<'a> SensorReplay<'a> {
    /// Borrows a script using the precedence rules of [FaultClock].
    pub fn new(rules: &'a [ObservationRule<SensorFault>]) -> Self {
        Self {
            script: FaultClock::new(rules),
            last_reading: None,
            last_tick: None,
        }
    }

    /// Clears the delivered reading and tick history for a new replay.
    pub fn reset(&mut self) {
        self.last_reading = None;
        self.last_tick = None;
    }

    /// A hold retains the original sample clock and returns `None` before
    /// the first reading. Invalid input leaves the replay state unchanged.
    pub fn observe(
        &mut self,
        clock: SimClock,
        value: f64,
    ) -> Result<Option<TimedReading>, SimError> {
        if self.last_tick.is_some_and(|last| clock.tick <= last) {
            return Err(SimError::OutOfOrderTick);
        }
        if !value.is_finite() {
            return Err(SimError::NonFiniteState);
        }
        let reading = match self.script.replacement(clock) {
            Some(SensorFault::Freeze) => self.last_reading,
            Some(SensorFault::Bias(offset)) => {
                let value = value + offset;
                if !value.is_finite() {
                    return Err(SimError::NonFiniteState);
                }
                Some(TimedReading { value, clock })
            }
            None => Some(TimedReading { value, clock }),
        };
        self.last_reading = reading;
        self.last_tick = Some(clock.tick);
        Ok(reading)
    }
}
