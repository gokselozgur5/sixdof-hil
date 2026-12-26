/// Errors from converting ECEF coordinates to WGS 84 geodetic coordinates.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GeodeticError {
    /// A Cartesian component is NaN or infinite.
    NonFiniteInput,
    /// Geodetic coordinates are undefined at the Earth center.
    EarthCenter,
    /// The point is inside the supported minimum geocentric radius.
    DeepInterior,
    /// Latitude did not converge within the iteration limit.
    NoConvergence,
    /// The ellipsoidal height cannot be represented as a finite value.
    UnrepresentableOutput,
}

impl std::fmt::Display for GeodeticError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            Self::NonFiniteInput => "Cartesian components must be finite",
            Self::EarthCenter => "geodetic coordinates are undefined at the Earth center",
            Self::DeepInterior => "point is inside the supported minimum geocentric radius",
            Self::NoConvergence => "latitude did not converge within the iteration limit",
            Self::UnrepresentableOutput => "ellipsoidal height is not finite",
        })
    }
}

impl std::error::Error for GeodeticError {}

use crate::geodesy::{ECCENTRICITY_SQUARED, SEMI_MAJOR_AXIS_M};
/// Convert WGS 84 ECEF [X, Y, Z] in meters to [latitude in degrees, east
/// longitude in degrees, ellipsoidal height in meters].
/// Longitude is in [-180, 180) and is zero on the rotation axis.
///
/// # Errors
/// Rejects nonfinite inputs, the Earth center, and radii at or below twice the
/// semi-major axis times eccentricity squared. Fails on nonconvergence or height overflow.
pub fn ecef_to_geodetic([x, y, z]: [f64; 3]) -> Result<[f64; 3], GeodeticError> {
    if ![x, y, z].into_iter().all(f64::is_finite) {
        return Err(GeodeticError::NonFiniteInput);
    }
    if x == 0.0 && y == 0.0 && z == 0.0 {
        return Err(GeodeticError::EarthCenter);
    }

    let scale = SEMI_MAJOR_AXIS_M.max(x.abs()).max(y.abs()).max(z.abs());
    let a = SEMI_MAJOR_AXIS_M / scale;
    let radial = (x / scale).hypot(y / scale);
    let vertical = z / scale;
    if radial.hypot(vertical) <= 2.0 * a * ECCENTRICITY_SQUARED {
        return Err(GeodeticError::DeepInterior);
    }

    let mut lat = vertical.atan2(radial);
    for _ in 0..64 {
        let (sin_lat, cos_lat) = lat.sin_cos();
        let normal_factor = (1.0 - ECCENTRICITY_SQUARED * sin_lat * sin_lat).sqrt();
        let correction = ECCENTRICITY_SQUARED * (a / normal_factor) * sin_lat;
        let next_lat = (vertical + correction).atan2(radial);
        if (next_lat - lat).abs() <= 4.0 * f64::EPSILON {
            // Project onto the ellipsoid normal to avoid division near the poles.
            let height = (radial * cos_lat + vertical * sin_lat - a * normal_factor) * scale;
            if !height.is_finite() {
                return Err(GeodeticError::UnrepresentableOutput);
            }
            let lon = match y.atan2(x).to_degrees() {
                _ if x == 0.0 && y == 0.0 => 0.0,
                degrees if degrees >= 180.0 => -180.0,
                degrees => degrees,
            };
            return Ok([lat.to_degrees(), lon, height]);
        }
        lat = next_lat;
    }
    Err(GeodeticError::NoConvergence)
}
