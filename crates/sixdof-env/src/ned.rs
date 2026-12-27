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

impl std::fmt::Display for NedError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            Self::NonFiniteInput => "local NED frame inputs must be finite",
            Self::InvalidLatitude => "origin latitude must be within [-90, 90] degrees",
            Self::UnrepresentableOutput => "Cartesian component is not finite",
        })
    }
}

impl std::error::Error for NedError {}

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

    /// Project an ECEF position in meters into this frame as [north, east, down].
    ///
    /// # Errors
    /// Rejects nonfinite inputs and unrepresentable results.
    pub fn ecef_to_ned(&self, ecef_m: [f64; 3]) -> Result<[f64; 3], NedError> {
        if !ecef_m.into_iter().all(f64::is_finite) {
            return Err(NedError::NonFiniteInput);
        }
        let dx = ecef_m[0] - self.origin_ecef_m[0];
        let dy = ecef_m[1] - self.origin_ecef_m[1];
        let dz = ecef_m[2] - self.origin_ecef_m[2];
        if ![dx, dy, dz].into_iter().all(f64::is_finite) {
            return Err(NedError::UnrepresentableOutput);
        }
        let ned_m = self.rotate_from_ecef([dx, dy, dz]);
        if !ned_m.into_iter().all(f64::is_finite) {
            return Err(NedError::UnrepresentableOutput);
        }
        Ok(ned_m)
    }

    /// Recover the ECEF position in meters from local [north, east, down].
    ///
    /// # Errors
    /// Rejects nonfinite inputs and unrepresentable results.
    pub fn ned_to_ecef(&self, ned_m: [f64; 3]) -> Result<[f64; 3], NedError> {
        if !ned_m.into_iter().all(f64::is_finite) {
            return Err(NedError::NonFiniteInput);
        }
        let [north, east, down] = ned_m;
        let dx = -self.sin_lat * self.cos_lon * north
            - self.sin_lon * east
            - self.cos_lat * self.cos_lon * down;
        let dy = -self.sin_lat * self.sin_lon * north + self.cos_lon * east
            - self.cos_lat * self.sin_lon * down;
        let dz = self.cos_lat * north - self.sin_lat * down;
        let ecef_m = [
            self.origin_ecef_m[0] + dx,
            self.origin_ecef_m[1] + dy,
            self.origin_ecef_m[2] + dz,
        ];
        if !ecef_m.into_iter().all(f64::is_finite) {
            return Err(NedError::UnrepresentableOutput);
        }
        Ok(ecef_m)
    }

    /// Rotate an ECEF vector into [north, east, down] without translating it.
    pub(crate) fn rotate_from_ecef(&self, vector: [f64; 3]) -> [f64; 3] {
        let [dx, dy, dz] = vector;
        let north = -self.sin_lat * self.cos_lon * dx - self.sin_lat * self.sin_lon * dy
            + self.cos_lat * dz;
        let east = -self.sin_lon * dx + self.cos_lon * dy;
        let down = -self.cos_lat * self.cos_lon * dx
            - self.cos_lat * self.sin_lon * dy
            - self.sin_lat * dz;
        [north, east, down]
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
