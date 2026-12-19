//! Sensor models for offline simulation.

#![forbid(unsafe_code)]

mod baro;
mod errors;
mod ideal;
mod mag;
mod schedule;

pub use baro::{pressure_altitude, simulated_pressure, BarometerError};
pub use errors::{AxisCalibration, ImuCalibrationError};
pub use ideal::{ideal_imu, IdealImuSample, ImuCalibration};
pub use mag::{magnetic_reading, MagnetometerError};
pub use schedule::{ClockOrderError, DeadlineOverflow, PeriodicSchedule};
