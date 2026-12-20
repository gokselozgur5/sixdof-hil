/// Errors from computing a tilt-compensated magnetic heading.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MagHeadingError {
    NonFiniteInput,
    DegenerateGravity,
    DegenerateField,
    UnobservableHeading,
    NonFiniteHeading,
}

const UNOBSERVABLE_RATIO: f64 = 1e-6;

fn scaled_norm(vector: [f64; 3]) -> Option<f64> {
    if !vector.into_iter().all(f64::is_finite) {
        return None;
    }
    let scale = vector.into_iter().map(f64::abs).fold(0.0, f64::max);
    if scale == 0.0 {
        return Some(0.0);
    }
    let [x, y, z] = vector.map(|component| component / scale);
    let norm = scale * (x * x + y * y + z * z).sqrt();
    norm.is_finite().then_some(norm)
}

fn horizontal_ratio(field_b: [f64; 3], gravity_b: [f64; 3], gravity_norm: f64) -> Option<f64> {
    let g_hat = gravity_b.map(|component| component / gravity_norm);
    if !g_hat.into_iter().all(f64::is_finite) {
        return None;
    }
    let scale = field_b.into_iter().map(f64::abs).fold(0.0, f64::max);
    let field = field_b.map(|component| component / scale);
    let projection = field[0] * g_hat[0] + field[1] * g_hat[1] + field[2] * g_hat[2];
    let horizontal = [
        field[0] - projection * g_hat[0],
        field[1] - projection * g_hat[1],
        field[2] - projection * g_hat[2],
    ];
    let ratio = scaled_norm(horizontal)? / scaled_norm(field)?;
    ratio.is_finite().then_some(ratio)
}

/// Clockwise magnetic heading of body forward, in radians on `(-pi, pi]`.
///
/// `gravity_b` is acceleration in forward/right/down, positive down when level.
pub fn tilt_compensated_heading(
    field_b: [f64; 3],
    gravity_b: [f64; 3],
) -> Result<f64, MagHeadingError> {
    if !field_b.into_iter().chain(gravity_b).all(f64::is_finite) {
        return Err(MagHeadingError::NonFiniteInput);
    }
    let Some(gravity_norm) = scaled_norm(gravity_b) else {
        return Err(MagHeadingError::NonFiniteInput);
    };
    let Some(field_norm) = scaled_norm(field_b) else {
        return Err(MagHeadingError::NonFiniteInput);
    };
    if gravity_norm == 0.0 {
        return Err(MagHeadingError::DegenerateGravity);
    }
    if field_norm == 0.0 {
        return Err(MagHeadingError::DegenerateField);
    }
    let Some(ratio) = horizontal_ratio(field_b, gravity_b, gravity_norm) else {
        return Err(MagHeadingError::NonFiniteInput);
    };
    if ratio <= UNOBSERVABLE_RATIO {
        return Err(MagHeadingError::UnobservableHeading);
    }
    Err(MagHeadingError::NonFiniteHeading)
}
