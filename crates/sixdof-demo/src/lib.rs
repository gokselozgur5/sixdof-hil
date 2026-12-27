//! Host demo: a drag-only body flown through a wind profile.
#![forbid(unsafe_code)]

pub mod export;
mod flight;
pub mod record;
pub mod scenario;
pub use flight::{step_drag_body, DragBody};

/// The single error type of the demo.
#[derive(Debug)]
pub enum DemoError {
    Dynamics(sixdof_dynamics::SimError),
    Wind(sixdof_env::WindProfileError),
    Air(sixdof_env::AirPropertiesError),
    OutsideAtmosphere,
    StepTooCoarse,
    Scenario(&'static str),
    Toml(toml::de::Error),
}

impl std::fmt::Display for DemoError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Dynamics(e) => e.fmt(f),
            Self::Wind(e) => e.fmt(f),
            Self::Air(e) => e.fmt(f),
            Self::OutsideAtmosphere => f.write_str("altitude is outside the standard atmosphere"),
            Self::StepTooCoarse => f.write_str("time step is too coarse for the drag"),
            Self::Scenario(reason) => f.write_str(reason),
            Self::Toml(e) => e.fmt(f),
        }
    }
}

impl std::error::Error for DemoError {}
