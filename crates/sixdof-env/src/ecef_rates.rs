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
