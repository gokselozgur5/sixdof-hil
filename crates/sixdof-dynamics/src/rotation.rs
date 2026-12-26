use std::fmt;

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
/// and results (including overflow) return `SimError::NonFiniteState`. Zero
/// inputs, underflowing product scales, and results without a normal-magnitude
/// component return `SimError::QuaternionDegenerate`.
pub fn hamilton_product(lhs: [f64; 4], rhs: [f64; 4]) -> Result<[f64; 4], SimError> {
    let lhs_scale = quaternion_scale(lhs)?;
    let rhs_scale = quaternion_scale(rhs)?;
    if lhs_scale * rhs_scale < f64::MIN_POSITIVE {
        return Err(SimError::QuaternionDegenerate);
    }
    let [aw, ax, ay, az] = lhs;
    let [bw, bx, by, bz] = rhs;
    let product = [
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    ];
    if quaternion_scale(product)? < f64::MIN_POSITIVE {
        return Err(SimError::QuaternionDegenerate);
    }
    Ok(product)
}

/// Rotate a forward/right/down body vector into local north/east/down.
pub fn body_to_ned(quat_nb: [f64; 4], vector_b: [f64; 3]) -> Result<[f64; 3], SimError> {
    let [w, x, y, z] = normalize_quaternion(quat_nb)?;
    let (xx, yy, zz) = (x * x, y * y, z * z);
    let (xy, xz, yz) = (x * y, x * z, y * z);
    let (wx, wy, wz) = (w * x, w * y, w * z);
    let rows = [
        [1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz), 2.0 * (xz + wy)],
        [2.0 * (xy + wz), 1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx)],
        [2.0 * (xz - wy), 2.0 * (yz + wx), 1.0 - 2.0 * (xx + yy)],
    ];
    let magnitude = vector_b.into_iter().map(f64::abs).fold(0.0, f64::max);
    // Bring tiny components into normal range before rounding the dot products.
    let scale = if magnitude.is_subnormal() {
        (1_u128 << 64) as f64
    } else {
        1.0
    };
    let [forward, right, down] = vector_b.map(|component| component * scale);
    let rotated = rows.map(|[a, b, c]| (a * forward + b * right + c * down) / scale);
    if rotated.iter().all(|component| component.is_finite()) {
        Ok(rotated)
    } else {
        Err(SimError::NonFiniteState)
    }
}

/// Rotate local north/east/down into body axes using the same body-to-NED quaternion.
pub fn ned_to_body(quat_nb: [f64; 4], vector_n: [f64; 3]) -> Result<[f64; 3], SimError> {
    let [w, x, y, z] = quat_nb;
    body_to_ned([w, -x, -y, -z], vector_n)
}

/// Why a matrix was refused as a rotation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RotationError {
    NonFinite,
    NotOrthonormal,
    Reflection,
}

impl fmt::Display for RotationError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::NonFinite => "rotation matrix entries must be finite",
            Self::NotOrthonormal => "rotation matrix rows must be orthonormal",
            Self::Reflection => "rotation matrix must be right-handed, not a reflection",
        })
    }
}

impl std::error::Error for RotationError {}

/// Check for a finite, right-handed frame with rows orthonormal within `1e-9`.
pub fn validate_rotation(rows: [[f64; 3]; 3]) -> Result<(), RotationError> {
    if !rows.iter().flatten().all(|v| v.is_finite()) {
        return Err(RotationError::NonFinite);
    }
    let dot = |u: [f64; 3], v: [f64; 3]| u[0] * v[0] + u[1] * v[1] + u[2] * v[2];
    let [x, y, z] = rows;
    let orthonormal = (0..3).all(|i| {
        (i..3).all(|j| (dot(rows[i], rows[j]) - f64::from(u8::from(i == j))).abs() <= 1e-9)
    });
    if !orthonormal {
        return Err(RotationError::NotOrthonormal);
    }
    // Orthonormal rows leave a determinant near +1 or -1.
    if dot(x, crate::types::cross(y, z)) < 0.0 {
        return Err(RotationError::Reflection);
    }
    Ok(())
}

/// Recover the unit quaternion of a row-major body-to-NED rotation matrix.
///
/// The first nonzero component is positive; magnitudes up to `1e-15` count as zero.
pub fn quaternion_from_rotation(rows: [[f64; 3]; 3]) -> Result<[f64; 4], RotationError> {
    validate_rotation(rows)?;
    let [[a, b, c], [d, e, f], [g, h, i]] = rows;
    // Each row is the quaternion times four of one component. Dividing by the
    // largest component keeps half turns (w = 0) well conditioned.
    let candidates = [
        [1.0 + a + e + i, h - f, c - g, d - b],
        [h - f, 1.0 + a - e - i, b + d, c + g],
        [c - g, b + d, 1.0 - a + e - i, f + h],
        [d - b, c + g, f + h, 1.0 - a - e + i],
    ];
    let largest = (1..4).fold(0, |best, k| {
        let larger = candidates[k][k] > candidates[best][best];
        if larger {
            k
        } else {
            best
        }
    });
    let row = candidates[largest];
    let norm = row.iter().map(|v| v * v).sum::<f64>().sqrt();
    let quat = row.map(|v| v / norm);
    let quat = quat.map(|v| if v.abs() <= 1e-15 { 0.0 } else { v });
    let negative = quat.iter().find(|v| **v != 0.0).is_some_and(|v| *v < 0.0);
    Ok(if negative {
        quat.map(|v| 0.0 - v)
    } else {
        quat
    })
}

/// Return the shortest rotation vector in radians, expressed in the previous body axes.
///
/// Both attitudes rotate body coordinates into NED. The interval in
/// nanoseconds must be positive; its magnitude does not scale displacement.
/// When the relative scalar is zero at floating-point precision, the first
/// nonzero axis component is positive.
pub fn relative_angular_displacement(
    previous_nb: [f64; 4],
    current_nb: [f64; 4],
    dt_ns: u64,
) -> Result<[f64; 3], SimError> {
    if dt_ns == 0 {
        return Err(SimError::InvalidStepSize);
    }
    let previous = scale_quaternion_by_exponent(previous_nb)?;
    let current = scale_quaternion_by_exponent(current_nb)?;
    if previous == current || previous == current.map(|component| -component) {
        return Ok([0.0; 3]);
    }

    let [w, x, y, z] = previous;
    let mut relative = [
        compensated_dot(previous, current),
        compensated_dot([-x, w, z, -y], current),
        compensated_dot([-y, -z, w, x], current),
        compensated_dot([-z, y, -x, w], current),
    ];
    if relative
        .iter()
        .find(|component| **component != 0.0)
        .is_some_and(|component| *component < 0.0)
    {
        relative = relative.map(|component| -component);
    }
    let [scalar, x, y, z] = relative;
    let magnitude = x.hypot(y).hypot(z);
    let scale = if magnitude == 0.0 {
        2.0
    } else {
        2.0 * magnitude.atan2(scalar) / magnitude
    };
    Ok([x, y, z].map(|component| component * scale))
}

fn scale_quaternion_by_exponent(quat: [f64; 4]) -> Result<[f64; 4], SimError> {
    let largest = quaternion_scale(quat)?;
    // Round the scale to a power of two to avoid rounding ratios before
    // the cancellations that determine the relative rotation's sign.
    let exponent = largest.to_bits() & f64::INFINITY.to_bits();
    let scale = f64::from_bits(exponent).max(f64::MIN_POSITIVE);
    Ok(quat.map(|component| component / scale))
}

fn compensated_dot(lhs: [f64; 4], rhs: [f64; 4]) -> f64 {
    let mut sum: f64 = 0.0;
    let mut correction = 0.0;
    for (a, b) in lhs.into_iter().zip(rhs) {
        let product = a * b;
        let next = sum + product;
        // Recover rounding errors of both the product and the addition.
        correction += a.mul_add(b, -product);
        correction += if sum.abs() >= product.abs() {
            (sum - next) + product
        } else {
            (product - next) + sum
        };
        sum = next;
    }
    sum + correction
}
