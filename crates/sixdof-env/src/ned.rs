use crate::{geodetic_to_ecef, EcefError};

/// Errors from constructing or applying a local NED tangent frame.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum NedError {
    /// An input is NaN or infinite.
    NonFiniteInput,
    /// Origin latitude is outside the inclusive range [-90, 90] degrees.
    InvalidLatitude,
    /// A Cartesian component cannot be represented as a finite value.
    UnrepresentableOutput,
}

/// Local north-east-down tangent frame with one fixed geodetic origin.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LocalNed {
    origin_ecef_m: [f64; 3],
    sin_lat: f64,
    cos_lat: f64,
    sin_lon: f64,
    cos_lon: f64,
}

impl LocalNed {
    /// Build a local NED frame at WGS 84 latitude and east longitude in
    /// degrees and ellipsoidal height in meters.
    /// Longitude wraps to [-180, 180) degrees. The origin stays fixed.
    ///
    /// # Errors
    /// Rejects nonfinite inputs, out-of-range latitude, and overflow.
    pub fn from_geodetic(lat_deg: f64, lon_deg: f64, height_m: f64) -> Result<Self, NedError> {
        let origin_ecef_m = geodetic_to_ecef(lat_deg, lon_deg, height_m).map_err(map_ecef_error)?;
        let lon_deg = wrap_longitude_deg(lon_deg);
        let (sin_lat, cos_lat) = lat_deg.to_radians().sin_cos();
        let (sin_lon, cos_lon) = lon_deg.to_radians().sin_cos();
        Ok(Self {
            origin_ecef_m,
            sin_lat,
            cos_lat,
            sin_lon,
            cos_lon,
        })
    }
}

fn map_ecef_error(error: EcefError) -> NedError {
    match error {
        EcefError::NonFiniteInput => NedError::NonFiniteInput,
        EcefError::InvalidLatitude => NedError::InvalidLatitude,
        EcefError::UnrepresentableOutput => NedError::UnrepresentableOutput,
    }
}

fn wrap_longitude_deg(lon_deg: f64) -> f64 {
    match lon_deg % 360.0 {
        value if value >= 180.0 => value - 360.0,
        value if value < -180.0 => value + 360.0,
        value => value,
    }
}
