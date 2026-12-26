use crate::{SimClock, SimError};

impl SimClock {
    /// Advances the clock by one tick and one step of simulation time.
    ///
    /// A zero step returns [SimError::InvalidStepSize]. Overflow in either
    /// counter returns [SimError::OutOfOrderTick]. Both errors leave the clock
    /// unchanged.
    pub fn advance(&mut self) -> Result<(), SimError> {
        if self.dt_ns == 0 {
            return Err(SimError::InvalidStepSize);
        }

        let tick = self.tick.checked_add(1).ok_or(SimError::OutOfOrderTick)?;
        let time_ns = self
            .time_ns
            .checked_add(self.dt_ns)
            .ok_or(SimError::OutOfOrderTick)?;

        self.tick = tick;
        self.time_ns = time_ns;
        Ok(())
    }
}

/// A simulation clock with elapsed time measured from a fixed absolute epoch.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct EpochClock {
    epoch_ns: u64,
    elapsed: SimClock,
}

impl EpochClock {
    /// Starts at tick zero and checks that the first step fits in absolute time.
    ///
    /// A zero step returns [SimError::InvalidStepSize]. An unrepresentable
    /// first timestamp returns [SimError::OutOfOrderTick].
    pub fn new(epoch_ns: u64, dt_ns: u64) -> Result<Self, SimError> {
        if dt_ns == 0 {
            return Err(SimError::InvalidStepSize);
        }
        epoch_ns
            .checked_add(dt_ns)
            .ok_or(SimError::OutOfOrderTick)?;

        Ok(Self {
            epoch_ns,
            elapsed: SimClock {
                tick: 0,
                time_ns: 0,
                dt_ns,
            },
        })
    }

    /// Returns a snapshot whose time is elapsed nanoseconds since the epoch.
    pub fn elapsed_clock(&self) -> SimClock {
        self.elapsed
    }

    /// Returns the absolute timestamp in nanoseconds.
    pub fn absolute_time_ns(&self) -> u64 {
        // Construction and advance ensure the sum is representable.
        self.epoch_ns + self.elapsed.time_ns
    }

    /// Advances one tick, leaving the clock unchanged on error.
    ///
    /// Overflow of the tick, elapsed time or absolute timestamp returns
    /// [SimError::OutOfOrderTick].
    pub fn advance(&mut self) -> Result<(), SimError> {
        let mut next = self.elapsed;
        next.advance()?;
        self.epoch_ns
            .checked_add(next.time_ns)
            .ok_or(SimError::OutOfOrderTick)?;
        self.elapsed = next;
        Ok(())
    }
}
