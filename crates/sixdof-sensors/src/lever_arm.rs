use sixdof_dynamics::SimError;

use crate::IdealImuSample;

/// Moves an ideal sample from the center of mass to a rigidly offset sensor.
///
/// The offset is in meters and the angular acceleration in radians per second
/// squared, both in forward/right/down body axes. The angular rate is
/// unchanged; `alpha x r + omega x (omega x r)` is added to the specific force.
///
/// # Errors
///
/// Returns [SimError::NonFiniteState] for non-finite inputs or results.
pub fn imu_at_offset(
    central: IdealImuSample,
    angular_acceleration_b: [f64; 3],
    offset_b: [f64; 3],
) -> Result<IdealImuSample, SimError> {
    let omega = central.angular_rate_b;
    let tangential = cross(angular_acceleration_b, offset_b);
    let centripetal = cross(omega, cross(omega, offset_b));
    let specific_force_b = std::array::from_fn(|i| {
        let delta = tangential[i] + centripetal[i];
        let force = central.specific_force_b[i];
        // Adding a zero would turn a negative zero reading positive.
        if delta == 0.0 {
            force
        } else {
            force + delta
        }
    });
    // Every non-finite input reaches at least one component of this sum.
    if !specific_force_b.into_iter().all(f64::is_finite) {
        return Err(SimError::NonFiniteState);
    }
    Ok(IdealImuSample {
        specific_force_b,
        ..central
    })
}

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
