//! Vehicle models for offline simulation.

#![forbid(unsafe_code)]

mod airdata;
mod velocity;

pub use airdata::{air_data, AirData, AirDataError};
pub use velocity::body_air_velocity;
