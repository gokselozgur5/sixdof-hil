use crate::geodesy::{ECCENTRICITY_SQUARED, SEMI_MAJOR_AXIS_M};

/// Convert geodetic latitude in degrees and ellipsoidal height in meters
/// to geocentric sine, cosine and radius in meters.
pub(crate) fn geodetic_to_geocentric(lat_deg: f64, height_m: f64) -> (f64, f64, f64) {
    let (sin_lat, cos_lat) = lat_deg.to_radians().sin_cos();
    let curvature_m =
        SEMI_MAJOR_AXIS_M / (1.0 - ECCENTRICITY_SQUARED * sin_lat * sin_lat).sqrt();
    let radial_m = (curvature_m + height_m) * cos_lat;
    let vertical_m = (curvature_m * (1.0 - ECCENTRICITY_SQUARED) + height_m) * sin_lat;
    let radius_m = radial_m.hypot(vertical_m);
    (vertical_m / radius_m, radial_m / radius_m, radius_m)
}

/// Wrap east longitude in degrees to [-180, 180).
pub(crate) fn wrap_longitude_deg(lon_deg: f64) -> f64 {
    match lon_deg % 360.0 {
        value if value >= 180.0 => value - 360.0,
        value if value < -180.0 => value + 360.0,
        value => value,
    }
}
