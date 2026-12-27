use std::fmt;

/// Errors from computing a tilt-compensated magnetic heading.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MagHeadingError {
    NonFiniteInput,
    DegenerateGravity,
    DegenerateField,
    UnobservableHeading,
    NonFiniteHeading,
}

impl fmt::Display for MagHeadingError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::NonFiniteInput => {
                "magnetic field and gravity inputs must be finite and representable"
            }
            Self::DegenerateGravity => "gravity vector has zero length",
            Self::DegenerateField => "magnetic field vector has zero length",
            Self::UnobservableHeading => {
                "heading is unobservable: magnetic field is parallel to gravity"
            }
            Self::NonFiniteHeading => "computed heading is not finite",
        })
    }
}

impl std::error::Error for MagHeadingError {}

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

fn derotated_heading(field_b: [f64; 3], gravity_b: [f64; 3]) -> f64 {
    let [gx, gy, gz] = gravity_b;
    let [bx, by, bz] = field_b;
    let phi = gy.atan2(gz);
    let (sin_phi, cos_phi) = phi.sin_cos();
    let theta = (-gx).atan2(gy * sin_phi + gz * cos_phi);
    let (sin_theta, cos_theta) = theta.sin_cos();
    let bfx = bx * cos_theta + by * sin_theta * sin_phi + bz * sin_theta * cos_phi;
    let bfy = by * cos_phi - bz * sin_phi;
    (-bfy).atan2(bfx)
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
    let heading = derotated_heading(field_b, gravity_b);
    if !heading.is_finite() {
        return Err(MagHeadingError::NonFiniteHeading);
    }
    // atan2 can return or round to -pi, which the documented range excludes.
    if heading <= -std::f64::consts::PI {
        return Ok(std::f64::consts::PI);
    }
    Ok(heading)
}
