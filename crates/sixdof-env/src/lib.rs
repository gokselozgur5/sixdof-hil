//! Environmental models for offline simulation.

#![forbid(unsafe_code)]

mod gravity;
mod isa;
mod wind;

pub use gravity::uniform_gravity_force;
pub use isa::{isa_atmosphere, IsaAtmosphere};
pub use wind::{relative_air_velocity, wind_shear_ned, WindShearError};
