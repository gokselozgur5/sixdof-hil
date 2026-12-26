//! Sensor models for offline simulation.

#![forbid(unsafe_code)]

mod baro;
mod errors;
mod ideal;
mod latency_order;
mod lever_arm;
mod mag;
mod mag_heading;
mod mount;
mod pvt;
mod quantize;
mod schedule;
mod sensor_model;
mod walk;
mod white;

pub use baro::{pressure_altitude, simulated_pressure, BarometerError};
pub use errors::{AxisCalibration, ImuCalibrationError};
pub use ideal::{ideal_imu, IdealImuSample, ImuCalibration};
pub use latency_order::LatencyOrderQueue;
pub use lever_arm::imu_at_offset;
pub use mag::{magnetic_reading, MagnetometerError};
pub use mag_heading::{tilt_compensated_heading, MagHeadingError};
pub use mount::{imu_in_mount_frame, MountError};
pub use pvt::{ideal_pvt, PvtObservation, PvtQueue, PvtQueueError, PvtSample};
pub use quantize::{quantize, QuantizeError, Quantized};
pub use schedule::{ClockOrderError, DeadlineOverflow, PeriodicSchedule};
pub use sensor_model::{AxisQuantizer, BaroSensor, ImuSensor, MagSensor, PvtSensor, SensorModel};
pub use walk::{BiasWalkError, ImuBiasWalk};
pub use white::{ImuWhiteNoise, WhiteNoiseError};
