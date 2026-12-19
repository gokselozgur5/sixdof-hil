//! Sensor models for offline simulation.

#![forbid(unsafe_code)]

mod ideal;
mod schedule;

pub use ideal::{ideal_imu, IdealImuSample};
pub use schedule::{ClockOrderError, DeadlineOverflow, PeriodicSchedule};
