use sixdof_dynamics::SimClock;
use std::{fmt, num::NonZeroU64, ops::RangeInclusive};

/// The clock did not advance in both tick and simulation time.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ClockOrderError;

impl fmt::Display for ClockOrderError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str("clock must advance in both tick and simulation time")
    }
}

impl std::error::Error for ClockOrderError {}

/// A sample deadline exceeds the range of the simulation clock.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DeadlineOverflow;

impl fmt::Display for DeadlineOverflow {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str("sample deadline exceeds the range of the simulation clock")
    }
}

impl std::error::Error for DeadlineOverflow {}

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

    /// Returns the absolute nanosecond deadline of a sample index.
    pub fn deadline_ns(&self, index: u64) -> Result<u64, DeadlineOverflow> {
        index
            .checked_mul(self.period_ns.get())
            .and_then(|offset| self.first_ns.checked_add(offset))
            .ok_or(DeadlineOverflow)
    }

    /// Returns all indices due in the elapsed interval in constant time.
    /// An unchanged tick and time return no indices. Errors preserve the cursor.
    pub fn poll(
        &mut self,
        clock: SimClock,
    ) -> Result<Option<RangeInclusive<u64>>, ClockOrderError> {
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
