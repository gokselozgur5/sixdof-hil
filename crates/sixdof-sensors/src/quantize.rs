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

/// A quantized three-axis reading.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Quantized {
    /// Whole counts times the axis scale, in the input's units.
    pub value: [f64; 3],
    /// Set where the rounded count exceeded the limit and was clipped.
    pub saturated: [bool; 3],
}

/// Rounds each axis to whole counts and clips it to `-limit..=limit`.
///
/// `scale` is in input units per count.
/// Ties round half away from zero, as [`f64::round`] does.
/// Clipping follows rounding, so a reading that rounds to the limit is not
/// saturated.
///
/// # Errors
///
/// Rejects scales that are not finite and positive, nonfinite values, and
/// nonfinite outputs.
pub fn quantize(
    values: [f64; 3],
    scale: [f64; 3],
    limit: [u32; 3],
) -> Result<Quantized, QuantizeError> {
    if !scale.into_iter().all(|s| s.is_finite() && s > 0.0) {
        return Err(QuantizeError::InvalidScale);
    }
    if !values.into_iter().all(f64::is_finite) {
        return Err(QuantizeError::NonFiniteInput);
    }
    let counts: [f64; 3] = std::array::from_fn(|i| (values[i] / scale[i]).round());
    let saturated = std::array::from_fn(|i| counts[i].abs() > f64::from(limit[i]));
    let value: [f64; 3] = std::array::from_fn(|i| {
        let max = f64::from(limit[i]);
        counts[i].clamp(-max, max) * scale[i]
    });
    if !value.into_iter().all(f64::is_finite) {
        return Err(QuantizeError::NonFiniteOutput);
    }
    Ok(Quantized { value, saturated })
}
