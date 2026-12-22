#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SimClock {
    pub tick: u64,
    pub time_ns: u64,
    pub dt_ns: u64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Wrench {
    pub force_b: [f64; 3],
    pub torque_b: [f64; 3],
}

impl Wrench {
    /// Expresses the same load about a new reference point in body axes.
    ///
    /// Supply the displacement from the old point to the new point in meters.
    /// The force is unchanged and the new torque is the old torque minus the
    /// cross product of the displacement and force.
    ///
    /// # Errors
    /// Returns [SimError::NonFiniteState] for non-finite inputs or arithmetic.
    pub fn translated(self, old_to_new_b: [f64; 3]) -> Result<Self, SimError> {
        let arm_torque = cross(old_to_new_b, self.force_b);
        let torque_b = std::array::from_fn(|i| self.torque_b[i] - arm_torque[i]);
        if !self.force_b.into_iter().chain(torque_b).all(f64::is_finite) {
            return Err(SimError::NonFiniteState);
        }
        Ok(Self {
            force_b: self.force_b,
            torque_b,
        })
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RigidBody6Dof {
    pub pos_ned: [f64; 3],
    pub vel_b: [f64; 3],
    pub quat_nb: [f64; 4],
    pub omega_b: [f64; 3],
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SimError {
    InvalidStepSize,
    NonPositiveMassOrInertia,
    NonFiniteState,
    QuaternionDegenerate,
    BufferTooSmall,
    MalformedCobsFrame,
    Crc32cMismatch,
    OutOfOrderTick,
}

pub(crate) fn cross([x, y, z]: [f64; 3], [a, b, c]: [f64; 3]) -> [f64; 3] {
    [y * c - z * b, z * a - x * c, x * b - y * a]
}
