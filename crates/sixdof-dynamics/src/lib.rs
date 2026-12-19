#![forbid(unsafe_code)]

mod clock;
mod rotation;
mod types;

pub use rotation::{hamilton_product, normalize_quaternion};
pub use types::{RigidBody6Dof, SimClock, SimError, Wrench};
