use std::fmt;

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

    /// Returns the translational and rotational power of this load in watts.
    ///
    /// The pair is the force dotted with the body velocity and the torque
    /// dotted with the body rate, both about the mass center in body axes.
    /// Gravity is not part of the wrench, so its power is not included.
    /// Transport and gyroscopic terms perform no work and do not appear.
    ///
    /// # Errors
    /// Returns [SimError::NonFiniteState] for non-finite inputs or arithmetic.
    pub fn power(self, vel_b: [f64; 3], omega_b: [f64; 3]) -> Result<(f64, f64), SimError> {
        let translational = dot(self.force_b, vel_b);
        let rotational = dot(self.torque_b, omega_b);
        if !translational.is_finite() || !rotational.is_finite() {
            return Err(SimError::NonFiniteState);
        }
        Ok((translational, rotational))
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

impl fmt::Display for SimError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::InvalidStepSize => "time step or response time is invalid",
            Self::NonPositiveMassOrInertia => {
                "mass must be positive and inertia symmetric positive definite"
            }
            Self::NonFiniteState => "value is not finite or is outside its valid range",
            Self::QuaternionDegenerate => "quaternion is degenerate and cannot be normalized",
            Self::BufferTooSmall => "buffer is too small",
            Self::MalformedCobsFrame => "COBS frame is malformed",
            Self::Crc32cMismatch => "CRC-32C checksum does not match",
            Self::OutOfOrderTick => "tick is out of order, skips a sample, or overflows the clock",
        })
    }
}

impl std::error::Error for SimError {}

pub(crate) fn cross([x, y, z]: [f64; 3], [a, b, c]: [f64; 3]) -> [f64; 3] {
    [y * c - z * b, z * a - x * c, x * b - y * a]
}

fn dot([x, y, z]: [f64; 3], [a, b, c]: [f64; 3]) -> f64 {
    x * a + y * b + z * c
}
