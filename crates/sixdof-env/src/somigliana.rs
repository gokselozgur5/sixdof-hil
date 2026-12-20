/// Errors from evaluating WGS 84 normal gravity.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SomiglianaError {
    /// Latitude is NaN or infinite.
    NonFiniteInput,
    /// Latitude is outside the inclusive range [-90, 90] degrees.
    InvalidLatitude,
}
