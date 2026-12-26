use std::fmt;

use crate::geodesy::{ECCENTRICITY_SQUARED, SEMI_MAJOR_AXIS_M};

/// Errors from converting WGS 84 geodetic coordinates to ECEF.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EcefError {
    /// An input is NaN or infinite.
    NonFiniteInput,
    /// Latitude is outside the inclusive range [-90, 90] degrees.
    InvalidLatitude,
    /// A Cartesian component is not finite.
    UnrepresentableOutput,
}

impl fmt::Display for EcefError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::NonFiniteInput => "geodetic latitude, longitude and height must be finite",
            Self::InvalidLatitude => "geodetic latitude must be within [-90, 90] degrees",
            Self::UnrepresentableOutput => "ECEF position is not finite",
        })
    }
}

impl std::error::Error for EcefError {}

/// Convert WGS 84 latitude and east longitude in degrees and ellipsoidal height
/// in meters to ECEF [X, Y, Z] in meters. X crosses the equator at Greenwich,
/// Y crosses it at 90 degrees east, and Z points north.
/// Longitude wraps to [-180, 180) degrees. Negative heights are accepted.
/// # Errors
/// Rejects nonfinite inputs, out-of-range latitude, and nonfinite results.
pub fn geodetic_to_ecef(lat_deg: f64, lon_deg: f64, height_m: f64) -> Result<[f64; 3], EcefError> {
    if ![lat_deg, lon_deg, height_m].into_iter().all(f64::is_finite) {
        return Err(EcefError::NonFiniteInput);
    }
    if !(-90.0..=90.0).contains(&lat_deg) {
        return Err(EcefError::InvalidLatitude);
    }
    let lon_deg = match lon_deg % 360.0 {
        value if value >= 180.0 => value - 360.0,
        value if value < -180.0 => value + 360.0,
        value => value,
    };
    let (sin_lat, cos_lat) = lat_deg.to_radians().sin_cos();
    let (sin_lon, cos_lon) = lon_deg.to_radians().sin_cos();
    let curvature_m = SEMI_MAJOR_AXIS_M / (1.0 - ECCENTRICITY_SQUARED * sin_lat * sin_lat).sqrt();
    let radial_m = if lat_deg.abs() == 90.0 {
        0.0
    } else {
        (curvature_m + height_m) * cos_lat
    };
    let z_m = (curvature_m * (1.0 - ECCENTRICITY_SQUARED) + height_m) * sin_lat;
    let ecef_m = [radial_m * cos_lon, radial_m * sin_lon, z_m];
    if !ecef_m.into_iter().all(f64::is_finite) {
        return Err(EcefError::UnrepresentableOutput);
    }
    Ok(ecef_m)
}
