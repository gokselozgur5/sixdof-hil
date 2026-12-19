/// Time derivatives of a rigid-body state for fixed-step integration.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StateDerivative {
    pub pos_dot_ned: [f64; 3],
    pub vel_dot_b: [f64; 3],
    pub quat_dot_nb: [f64; 4],
    pub omega_dot_b: [f64; 3],
}
