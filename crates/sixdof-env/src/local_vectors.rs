//! Rotate ECEF velocities and covariances into a fixed local NED frame.

/// Errors from transforming velocities or covariances into local NED.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LocalVectorError {
    /// An input is NaN or infinite.
    NonFiniteInput,
    /// A transformed component is not finite.
    UnrepresentableOutput,
}
