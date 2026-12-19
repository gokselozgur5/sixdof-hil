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
