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
