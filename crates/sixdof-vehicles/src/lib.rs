//! Vehicle models for offline simulation.

#![forbid(unsafe_code)]

mod airdata;
mod airframe;
mod coefficients;
mod gear;
mod loads;
mod stall;
mod table;
mod tilt;
mod trim_report;
mod velocity;
mod wing;

pub use airdata::{air_data, AirData, AirDataError};
pub use airframe::{GearAirframe, VehicleAirframe};
pub use coefficients::WingCoefficients;
pub use gear::{contact_wrench, GearContact, GearError};
pub use loads::{WingLoadError, WingReference};
pub use stall::{StallBlend, StallError};
pub use table::{TableError, WingTable};
pub use tilt::{tilted_load, TiltError};
pub use trim_report::{TrimAxis, TrimReport, TrimReportError};
pub use velocity::body_air_velocity;
pub use wing::{stalled_wing_load, wing_load, WingError};
