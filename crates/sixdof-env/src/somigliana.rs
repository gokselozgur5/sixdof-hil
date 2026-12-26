use crate::geodesy::ECCENTRICITY_SQUARED;

/// WGS 84 theoretical gravity at the equator, in meters per second squared.
const EQUATORIAL_GRAVITY_M_S2: f64 = 9.780_325_335_9;
/// Somigliana formula constant for WGS 84 normal gravity.
const SOMIGLIANA_K: f64 = 0.001_931_852_652_41;

/// Errors from evaluating WGS 84 normal gravity.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SomiglianaError {
    /// Latitude is NaN or infinite.
    NonFiniteInput,
    /// Latitude is outside the inclusive range [-90, 90] degrees.
    InvalidLatitude,
}

impl std::fmt::Display for SomiglianaError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            Self::NonFiniteInput => "gravity latitude must be finite",
            Self::InvalidLatitude => "gravity latitude must be within [-90, 90] degrees",
        })
    }
}

impl std::error::Error for SomiglianaError {}

/// Evaluate WGS 84 normal gravity on the ellipsoid from geodetic latitude
/// in degrees. Returns local downward acceleration in meters per second
/// squared. The result is independent of longitude and ellipsoidal height.
///
/// # Errors
/// Rejects nonfinite latitude and latitude outside [-90, 90] degrees.
pub fn somigliana_gravity_m_s2(lat_deg: f64) -> Result<f64, SomiglianaError> {
    if !lat_deg.is_finite() {
        return Err(SomiglianaError::NonFiniteInput);
    }
    if !(-90.0..=90.0).contains(&lat_deg) {
        return Err(SomiglianaError::InvalidLatitude);
    }
    let sin_lat = lat_deg.to_radians().sin();
    let sin_squared = sin_lat * sin_lat;
    let gravity_m_s2 = EQUATORIAL_GRAVITY_M_S2 * (1.0 + SOMIGLIANA_K * sin_squared)
        / (1.0 - ECCENTRICITY_SQUARED * sin_squared).sqrt();
    Ok(gravity_m_s2)
}
