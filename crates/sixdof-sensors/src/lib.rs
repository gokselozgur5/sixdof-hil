//! Sensor models for offline simulation.

#![forbid(unsafe_code)]

mod schedule;
pub use schedule::{ClockOrderError, DeadlineOverflow, PeriodicSchedule};
