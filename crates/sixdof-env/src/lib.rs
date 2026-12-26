//! Environmental models for offline simulation.

#![forbid(unsafe_code)]

mod air;
mod ecef;
mod ecef_rates;
mod field;
mod field_coeff;
mod field_geo;
mod field_legendre;
mod field_synth;
mod field_terms;
mod geodesy;
mod geodetic;
mod gravity;
mod gust;
mod isa;
mod lag;
mod local_vectors;
mod longitude;
mod mach;
mod ned;
mod noise;
mod somigliana;
mod wind;
mod wrench;

pub use air::{air_density, speed_of_sound, AirPropertiesError};
pub use ecef::{geodetic_to_ecef, EcefError};
pub use ecef_rates::{geodetic_jacobian, geodetic_rates_to_ecef, EcefRatesError, GeodeticJacobian};
pub use field::{geomagnetic_field, geomagnetic_field_on_date, FieldError, GeomagneticField};
pub use geodetic::{ecef_to_geodetic, GeodeticError};
pub use gravity::uniform_gravity_force;
pub use gust::{DrydenGust, GustError};
pub use isa::{density_altitude, isa_atmosphere, pressure_altitude, IsaAtmosphere};
pub use lag::{ActuatorLag, LagError};
pub use local_vectors::{ecef_covariance_to_ned, ecef_velocity_to_ned, LocalVectorError};
pub use longitude::{unwrap_longitude_series, LongitudeError};
pub use mach::{airflow_diagnostics, AirflowDiagnostics, AirflowError};
pub use ned::{LocalNed, NedError};
pub use somigliana::{somigliana_gravity_m_s2, SomiglianaError};
pub use wind::{
    relative_air_velocity, wind_shear_ned, WindLayer, WindProfile, WindProfileError, WindShearError,
};
pub use wrench::{sum_body_wrench, AppliedLoad};
