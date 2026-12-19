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
