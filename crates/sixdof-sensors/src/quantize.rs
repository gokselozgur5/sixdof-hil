use std::fmt;

/// An invalid quantizer configuration or reading.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum QuantizeError {
    /// A scale was zero, negative, or nonfinite.
    InvalidScale,
    /// An input value was NaN or infinite.
    NonFiniteInput,
    /// A count times its scale exceeded the finite range.
    NonFiniteOutput,
}

impl fmt::Display for QuantizeError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::InvalidScale => "quantization scale must be finite and positive",
            Self::NonFiniteInput => "quantization input must be finite",
            Self::NonFiniteOutput => "quantization produced a nonfinite output",
        })
    }
}

impl std::error::Error for QuantizeError {}
