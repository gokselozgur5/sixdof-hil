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

/// Multiply two Hamilton quaternions without changing their magnitudes first.
///
/// For unit attitudes, the right-hand rotation acts first. Non-finite inputs
/// or outputs and zero inputs or outputs are rejected.
pub fn hamilton_product(lhs: [f64; 4], rhs: [f64; 4]) -> Result<[f64; 4], SimError> {
    quaternion_scale(lhs)?;
    quaternion_scale(rhs)?;
    let [aw, ax, ay, az] = lhs;
    let [bw, bx, by, bz] = rhs;
    let product = [
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    ];
    quaternion_scale(product)?;
    Ok(product)
}
