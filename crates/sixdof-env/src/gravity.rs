use sixdof_dynamics::{ned_to_body, MassProperties, SimError};

const STANDARD_GRAVITY_M_S2: f64 = 9.80665;

/// Returns the uniform gravity force in body forward/right/down axes, in newtons.
///
/// Uses standard gravity along positive local NED down. The Hamilton
/// quaternion `quat_nb` maps body axes to NED and is normalized by the frame
/// transform. Gravity acts through the center of mass and adds no torque.
///
/// When including this force in the body wrench, pass `[0.0; 3]` as the
/// separate NED gravity argument to the dynamics integrator. Applying both
/// counts gravity twice. The integrator holds the body wrench fixed within
/// each step, so recompute this force for each new attitude before stepping.
///
/// Returns [SimError::QuaternionDegenerate] for a zero quaternion and
/// [SimError::NonFiniteState] for a non-finite quaternion or force overflow.
pub fn uniform_gravity_force(
    mass: &MassProperties,
    quat_nb: [f64; 4],
) -> Result<[f64; 3], SimError> {
    let acceleration_b = ned_to_body(quat_nb, [0.0, 0.0, STANDARD_GRAVITY_M_S2])?;
    let force_b = acceleration_b.map(|component| mass.mass() * component);
    if force_b.into_iter().all(f64::is_finite) {
        Ok(force_b)
    } else {
        Err(SimError::NonFiniteState)
    }
}
