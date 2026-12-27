use crate::{normalize_quaternion, RigidBody6Dof, SimClock, SimError};

/// The body state and clock needed to resume [RigidBody6Dof::step].
///
/// Mass properties, wrench and gravity are step inputs and are not stored.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Snapshot {
    body: RigidBody6Dof,
    clock: SimClock,
}

impl Snapshot {
    /// Captures a body and clock after checking that they are consistent.
    ///
    /// A zero step returns [SimError::InvalidStepSize]. A time earlier than
    /// tick times step, or a product that overflows, returns
    /// [SimError::OutOfOrderTick]. A later time is accepted as a run that
    /// started at a nonzero time. A non-finite body value returns
    /// [SimError::NonFiniteState]. A zero quaternion returns
    /// [SimError::QuaternionDegenerate].
    pub fn new(body: RigidBody6Dof, clock: SimClock) -> Result<Self, SimError> {
        if clock.dt_ns == 0 {
            return Err(SimError::InvalidStepSize);
        }
        let elapsed = clock.tick.checked_mul(clock.dt_ns);
        if elapsed.is_none_or(|elapsed| elapsed > clock.time_ns) {
            return Err(SimError::OutOfOrderTick);
        }
        let finite = body
            .pos_ned
            .into_iter()
            .chain(body.vel_b)
            .chain(body.quat_nb)
            .chain(body.omega_b)
            .all(f64::is_finite);
        if !finite {
            return Err(SimError::NonFiniteState);
        }
        normalize_quaternion(body.quat_nb)?;
        Ok(Self { body, clock })
    }

    /// Returns the saved body and clock, bit for bit.
    pub fn restore(self) -> (RigidBody6Dof, SimClock) {
        (self.body, self.clock)
    }
}
