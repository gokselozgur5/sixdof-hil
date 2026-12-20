/// Errors from unwrapping a recorded longitude series.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LongitudeError {
    /// A recorded longitude is NaN or infinite.
    NonFiniteInput,
    /// The output slice length does not match the input.
    LengthMismatch,
    /// An unwrapped longitude is not finite.
    UnrepresentableOutput,
}
