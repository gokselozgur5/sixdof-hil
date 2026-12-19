use crate::SimError;

/// Normalize a finite, nonzero Hamilton quaternion in `[w, x, y, z]` order.
pub fn normalize_quaternion(quat: [f64; 4]) -> Result<[f64; 4], SimError> {
    let scale = quaternion_scale(quat)?;
    let scaled = quat.map(|component| component / scale);
    let [w, x, y, z] = scaled;
    let norm = (w * w + x * x + y * y + z * z).sqrt();
    Ok(scaled.map(|component| component / norm))
}

fn quaternion_scale(quat: [f64; 4]) -> Result<f64, SimError> {
    if !quat.iter().all(|component| component.is_finite()) {
        return Err(SimError::NonFiniteState);
    }

    let scale = quat.into_iter().map(f64::abs).fold(0.0, f64::max);
    if scale == 0.0 {
        return Err(SimError::QuaternionDegenerate);
    }
    Ok(scale)
}
