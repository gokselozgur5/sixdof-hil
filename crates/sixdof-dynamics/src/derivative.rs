use crate::{body_to_ned, ned_to_body, MassProperties, RigidBody6Dof, SimError, Wrench};

/// Time derivatives of a rigid-body state for fixed-step integration.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StateDerivative {
    pub pos_dot_ned: [f64; 3],
    pub vel_dot_b: [f64; 3],
    pub quat_dot_nb: [f64; 4],
    pub omega_dot_b: [f64; 3],
}

impl RigidBody6Dof {
    /// Evaluates the Newton–Euler equations with inputs held fixed.
    ///
    /// Supply gravity as a NED acceleration and the applied wrench in body
    /// axes, excluding gravity. The quaternion rate uses the supplied stage
    /// quaternion. Frame transforms normalize the quaternion internally.
    ///
    /// Returns [SimError::QuaternionDegenerate] for a zero quaternion and
    /// [SimError::NonFiniteState] for non-finite inputs or arithmetic.
    pub fn derivative(
        &self,
        mass: &MassProperties,
        wrench: Wrench,
        gravity_ned: [f64; 3],
    ) -> Result<StateDerivative, SimError> {
        let omega = self.omega_b;
        let velocity = self.vel_b;
        let Wrench { force_b, torque_b } = wrench;
        if !self.pos_ned.into_iter().all(f64::is_finite) {
            return Err(SimError::NonFiniteState);
        }
        let pos_dot_ned = body_to_ned(self.quat_nb, velocity)?;
        let gravity_b = ned_to_body(self.quat_nb, gravity_ned)?;
        let transport = cross(omega, velocity);
        let vel_dot_b =
            std::array::from_fn(|i| force_b[i] / mass.mass() + gravity_b[i] - transport[i]);
        let gyroscopic = cross(omega, mass.inertia_mul(omega)?);
        let omega_dot_b =
            mass.inertia_solve(std::array::from_fn(|i| torque_b[i] - gyroscopic[i]))?;
        let [w, x, y, z] = self.quat_nb;
        let [a, b, c] = omega;
        let quat_dot_nb = [
            -(x * a + y * b + z * c),
            w * a + y * c - z * b,
            w * b + z * a - x * c,
            w * c + x * b - y * a,
        ]
        .map(|value| 0.5 * value);
        if !vel_dot_b.into_iter().chain(quat_dot_nb).all(f64::is_finite) {
            return Err(SimError::NonFiniteState);
        }
        Ok(StateDerivative {
            pos_dot_ned,
            vel_dot_b,
            quat_dot_nb,
            omega_dot_b,
        })
    }
}

fn cross([x, y, z]: [f64; 3], [a, b, c]: [f64; 3]) -> [f64; 3] {
    [y * c - z * b, z * a - x * c, x * b - y * a]
}
