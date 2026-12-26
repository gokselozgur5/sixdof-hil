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

impl std::fmt::Display for LongitudeError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            Self::NonFiniteInput => "recorded longitude must be finite",
            Self::LengthMismatch => "output slice length does not match the input",
            Self::UnrepresentableOutput => "unwrapped longitude is not finite",
        })
    }
}

impl std::error::Error for LongitudeError {}

/// Map a longitude increment into (-180, 180] degrees.
/// An exact half-turn is taken as +180 degrees east.
fn wrapped_increment_deg(delta_deg: f64) -> f64 {
    let wrapped = (delta_deg + 180.0).rem_euclid(360.0) - 180.0;
    if wrapped == -180.0 {
        180.0
    } else {
        wrapped
    }
}

/// Unwrap recorded east longitudes in degrees across the date line.
///
/// `None` is an explicit gap that resets continuity. The first sample of
/// each continuous segment is copied as recorded. Later samples add the
/// wrapped increment in (-180, 180] degrees.
///
/// # Errors
/// Rejects length mismatch, nonfinite samples, and nonfinite results.
pub fn unwrap_longitude_series(
    records: &[Option<f64>],
    unwrapped_deg: &mut [Option<f64>],
) -> Result<(), LongitudeError> {
    if records.len() != unwrapped_deg.len() {
        return Err(LongitudeError::LengthMismatch);
    }

    let mut previous = None;
    for (record, output) in records.iter().zip(unwrapped_deg.iter_mut()) {
        let Some(lon_deg) = *record else {
            previous = None;
            *output = None;
            continue;
        };
        if !lon_deg.is_finite() {
            return Err(LongitudeError::NonFiniteInput);
        }
        let next = match previous {
            None => lon_deg,
            Some(prev) => prev + wrapped_increment_deg(lon_deg - prev),
        };
        if !next.is_finite() {
            return Err(LongitudeError::UnrepresentableOutput);
        }
        previous = Some(next);
        *output = Some(next);
    }
    Ok(())
}
