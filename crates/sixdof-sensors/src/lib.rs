//! Sensor models for offline simulation.

#![forbid(unsafe_code)]

mod baro;
mod ideal;
mod schedule;

pub use baro::{pressure_altitude, simulated_pressure, BarometerError};
pub use ideal::{ideal_imu, IdealImuSample};
pub use schedule::{ClockOrderError, DeadlineOverflow, PeriodicSchedule};
