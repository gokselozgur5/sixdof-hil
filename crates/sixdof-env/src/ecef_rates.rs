use crate::geodesy::{ECCENTRICITY_SQUARED, SEMI_MAJOR_AXIS_M};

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
