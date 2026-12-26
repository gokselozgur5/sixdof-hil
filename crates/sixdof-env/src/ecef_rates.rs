use std::fmt;

use crate::geodesy::{ECCENTRICITY_SQUARED, SEMI_MAJOR_AXIS_M};

const DEG_TO_RAD: f64 = std::f64::consts::PI / 180.0;

/// Errors from evaluating the geodetic Jacobian or mapping ECEF rates.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EcefRatesError {
    /// An input is NaN or infinite.
    NonFiniteInput,
    /// Latitude is outside the inclusive range [-90, 90] degrees.
    InvalidLatitude,
    /// A Jacobian or ECEF component is not finite.
    UnrepresentableOutput,
}

impl fmt::Display for EcefRatesError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::NonFiniteInput => "geodetic position and rates must be finite",
            Self::InvalidLatitude => "latitude for ECEF rates must be within [-90, 90] degrees",
            Self::UnrepresentableOutput => "Jacobian or ECEF velocity is not finite",
        })
    }
}

impl std::error::Error for EcefRatesError {}

/// Jacobian of ECEF meters with respect to geodetic coordinates.
///
/// Rows are ECEF X, Y and Z. Columns are latitude in degrees, longitude in
/// degrees, and ellipsoidal height in meters.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GeodeticJacobian {
    /// Meters per degree, meters per degree, and meters per meter.
    pub ecef_m_per_unit: [[f64; 3]; 3],
    /// Rank of the Jacobian. Two at the geographic poles, otherwise three.
    pub rank: u8,
}

fn wrap_longitude_deg(lon_deg: f64) -> f64 {
    match lon_deg % 360.0 {
        value if value >= 180.0 => value - 360.0,
        value if value < -180.0 => value + 360.0,
        value => value,
    }
}

fn validate_geodetic(lat_deg: f64, lon_deg: f64, height_m: f64) -> Result<(), EcefRatesError> {
    if ![lat_deg, lon_deg, height_m].into_iter().all(f64::is_finite) {
        return Err(EcefRatesError::NonFiniteInput);
    }
    if !(-90.0..=90.0).contains(&lat_deg) {
        return Err(EcefRatesError::InvalidLatitude);
    }
    Ok(())
}

fn curvature_terms(lat_deg: f64, height_m: f64) -> (f64, f64, f64, f64, f64) {
    let (sin_lat, cos_lat) = lat_deg.to_radians().sin_cos();
    let w2 = 1.0 - ECCENTRICITY_SQUARED * sin_lat * sin_lat;
    let n = SEMI_MAJOR_AXIS_M / w2.sqrt();
    let dn = SEMI_MAJOR_AXIS_M * ECCENTRICITY_SQUARED * sin_lat * cos_lat / (w2 * w2.sqrt());
    let polar = lat_deg.abs() == 90.0;
    let radial = if polar { 0.0 } else { (n + height_m) * cos_lat };
    let d_radial = dn * cos_lat - (n + height_m) * sin_lat;
    let d_z = dn * (1.0 - ECCENTRICITY_SQUARED) * sin_lat
        + (n * (1.0 - ECCENTRICITY_SQUARED) + height_m) * cos_lat;
    (radial, d_radial, d_z, sin_lat, cos_lat)
}

/// Evaluate the WGS 84 Jacobian of ECEF meters with respect to latitude and
/// longitude in degrees and ellipsoidal height in meters.
///
/// Longitude wraps to [-180, 180) degrees. Rank is two at the poles, where a
/// longitude change does not move the ECEF position.
///
/// # Errors
/// Rejects nonfinite inputs, out-of-range latitude, and nonfinite results.
pub fn geodetic_jacobian(
    lat_deg: f64,
    lon_deg: f64,
    height_m: f64,
) -> Result<GeodeticJacobian, EcefRatesError> {
    validate_geodetic(lat_deg, lon_deg, height_m)?;
    let (sin_lon, cos_lon) = wrap_longitude_deg(lon_deg).to_radians().sin_cos();
    let (radial, d_radial, d_z, sin_lat, cos_lat) = curvature_terms(lat_deg, height_m);
    let lon_m_per_deg = radial * DEG_TO_RAD;
    let j = [
        [
            d_radial * cos_lon * DEG_TO_RAD,
            -lon_m_per_deg * sin_lon,
            cos_lat * cos_lon,
        ],
        [
            d_radial * sin_lon * DEG_TO_RAD,
            lon_m_per_deg * cos_lon,
            cos_lat * sin_lon,
        ],
        [d_z * DEG_TO_RAD, 0.0, sin_lat],
    ];
    if !j.iter().flatten().copied().all(f64::is_finite) {
        return Err(EcefRatesError::UnrepresentableOutput);
    }
    Ok(GeodeticJacobian {
        ecef_m_per_unit: j,
        rank: if lat_deg.abs() == 90.0 { 2 } else { 3 },
    })
}

/// Map geodetic rates in degrees per second and meters per second to ECEF
/// velocity in meters per second.
///
/// # Errors
/// Rejects nonfinite inputs, out-of-range latitude, and nonfinite results.
pub fn geodetic_rates_to_ecef(
    lat_deg: f64,
    lon_deg: f64,
    height_m: f64,
    rates: [f64; 3],
) -> Result<[f64; 3], EcefRatesError> {
    if !rates.into_iter().all(f64::is_finite) {
        return Err(EcefRatesError::NonFiniteInput);
    }
    let jacobian = geodetic_jacobian(lat_deg, lon_deg, height_m)?;
    let ecef_m_s = jacobian
        .ecef_m_per_unit
        .map(|row| row[0] * rates[0] + row[1] * rates[1] + row[2] * rates[2]);
    if !ecef_m_s.into_iter().all(f64::is_finite) {
        return Err(EcefRatesError::UnrepresentableOutput);
    }
    Ok(ecef_m_s)
}
