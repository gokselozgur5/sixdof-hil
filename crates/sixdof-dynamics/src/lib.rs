#![forbid(unsafe_code)]

mod clock;
mod derivative;
mod inertia;
mod point_state;
mod rk4;
mod rotation;
mod snapshot;
mod types;

pub use clock::EpochClock;
pub use derivative::StateDerivative;
pub use inertia::MassProperties;
pub use point_state::PointState;
pub use rotation::{
    body_to_ned, hamilton_product, ned_to_body, normalize_quaternion, quaternion_from_rotation,
    relative_angular_displacement, validate_rotation, RotationError,
};
pub use snapshot::Snapshot;
pub use types::{RigidBody6Dof, SimClock, SimError, Wrench};
