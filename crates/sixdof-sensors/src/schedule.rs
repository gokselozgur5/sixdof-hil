use sixdof_dynamics::SimClock;
use std::{num::NonZeroU64, ops::RangeInclusive as Indices};

/// The clock did not advance in both tick and simulation time.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ClockOrderError;

/// A fixed nanosecond period with an absolute phase and zero-based sample indices.
#[derive(Debug, Clone)]
pub struct PeriodicSchedule {
    period_ns: NonZeroU64,
    first_ns: u64,
    previous: SimClock,
}

impl PeriodicSchedule {
    /// Sets the deadline of index zero and excludes deadlines at or before `start`.
    pub fn new(period_ns: NonZeroU64, first_ns: u64, start: SimClock) -> Self {
        Self {
            period_ns,
            first_ns,
            previous: start,
        }
    }

    /// Returns all indices due in the elapsed interval in constant time.
    /// An unchanged tick and time return no indices. Errors preserve the cursor.
    pub fn poll(&mut self, clock: SimClock) -> Result<Option<Indices<u64>>, ClockOrderError> {
        let previous = self.previous;
        if (clock.tick, clock.time_ns) == (previous.tick, previous.time_ns) {
            return Ok(None);
        }
        if clock.tick <= previous.tick || clock.time_ns <= previous.time_ns {
            return Err(ClockOrderError);
        }

        self.previous = clock;
        let period = self.period_ns.get();
        let Some(elapsed) = clock.time_ns.checked_sub(self.first_ns) else {
            return Ok(None);
        };
        let lower = previous.time_ns + 1; // Strict time advancement bounds this addition.
        let first = lower.saturating_sub(self.first_ns).div_ceil(period);
        let last = elapsed / period;
        Ok((first <= last).then_some(first..=last))
    }
}
