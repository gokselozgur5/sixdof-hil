use crate::FaultInjector;
use sixdof_dynamics::{SimClock, SimError};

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

    /// Returns the inclusive start tick.
    pub fn start(self) -> u64 {
        self.start
    }

    /// Returns the exclusive end tick.
    pub fn end(self) -> u64 {
        self.end
    }
}

/// Replaces an observation during a checked tick interval.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ObservationRule<T> {
    pub interval: TickInterval,
    pub replacement: T,
}

/// A borrowed script for observations of a single type.
#[derive(Clone, Copy, Debug)]
pub struct FaultClock<'a, T> {
    rules: &'a [ObservationRule<T>],
}

impl<'a, T: Copy> FaultClock<'a, T> {
    /// Borrows rules in script order. Rules may overlap and need no sorting.
    pub fn new(rules: &'a [ObservationRule<T>]) -> Self {
        Self { rules }
    }

    /// Returns an observation for `clock.tick` while preserving `truth`.
    ///
    /// Among active rules, the latest start wins. For equal starts, the
    /// last rule in script order wins. With no active rule, returns the truth.
    pub fn observe(&self, clock: SimClock, truth: &T) -> T {
        self.replacement(clock).unwrap_or(*truth)
    }

    pub(crate) fn replacement(&self, clock: SimClock) -> Option<T> {
        self.rules
            .iter()
            .filter(|rule| rule.interval.contains(clock.tick))
            .max_by_key(|rule| rule.interval.start)
            .map(|rule| rule.replacement)
    }
}

impl<T: Copy> FaultInjector<T> for FaultClock<'_, T> {
    fn apply(&mut self, clock: SimClock, target: &mut T) -> Result<(), SimError> {
        *target = self.observe(clock, target);
        Ok(())
    }
}
