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
