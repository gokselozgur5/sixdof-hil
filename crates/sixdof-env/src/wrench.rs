use sixdof_dynamics::{SimError, Wrench};

/// A load expressed in body forward/right/down axes.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AppliedLoad {
    /// Displacement from the body origin to the load application point, in meters.
    pub offset_b: [f64; 3],
    /// Force at the application point, in newtons.
    pub force_b: [f64; 3],
    /// Intrinsic moment at the application point, in newton-meters.
    pub torque_b: [f64; 3],
}

/// Sums loads in slice order into a wrench at the body origin.
///
/// Each load contributes its intrinsic moment plus `offset_b × force_b`.
/// An empty slice yields zero force and torque.
///
/// # Errors
/// Returns [SimError::NonFiniteState] for non-finite inputs or arithmetic.
pub fn sum_body_wrench(loads: &[AppliedLoad]) -> Result<Wrench, SimError> {
    let mut total = Wrench {
        force_b: [0.0; 3],
        torque_b: [0.0; 3],
    };

    for load in loads {
        let [x, y, z] = load.offset_b;
        let [fx, fy, fz] = load.force_b;
        let arm_torque = [y * fz - z * fy, z * fx - x * fz, x * fy - y * fx];

        for (axis, arm_moment) in arm_torque.into_iter().enumerate() {
            total.force_b[axis] += load.force_b[axis];
            total.torque_b[axis] += load.torque_b[axis] + arm_moment;
            if !total.force_b[axis].is_finite() || !total.torque_b[axis].is_finite() {
                return Err(SimError::NonFiniteState);
            }
        }
    }

    Ok(total)
}
