//! Vehicle models for offline simulation.

#![forbid(unsafe_code)]

mod airdata;
mod tilt;
mod velocity;

pub use airdata::{air_data, AirData, AirDataError};
pub use tilt::{tilted_load, TiltError};
pub use velocity::body_air_velocity;
