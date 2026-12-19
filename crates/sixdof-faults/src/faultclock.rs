use std::fmt;

/// A range whose end tick is at or before its start.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct InvalidTickRange {
    pub start: u64,
    pub end: u64,
}

impl fmt::Display for InvalidTickRange {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "end tick {} must follow start tick {}",
            self.end, self.start
        )
    }
}

impl std::error::Error for InvalidTickRange {}

/// A nonempty half-open range of simulation ticks.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TickInterval {
    start: u64,
    end: u64,
}

impl TickInterval {
    /// Constructs a range that includes `start` and excludes `end`.
    pub fn new(start: u64, end: u64) -> Result<Self, InvalidTickRange> {
        if start >= end {
            return Err(InvalidTickRange { start, end });
        }
        Ok(Self { start, end })
    }

    /// Returns whether the tick is in the interval.
    pub fn contains(self, tick: u64) -> bool {
        self.start <= tick && tick < self.end
    }
}
