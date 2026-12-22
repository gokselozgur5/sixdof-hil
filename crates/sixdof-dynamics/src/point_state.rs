use crate::types::cross;
use crate::{body_to_ned, RigidBody6Dof, SimError, StateDerivative};

/// Velocity and inertial acceleration of a body-fixed point in local NED axes.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PointState {
    pub vel_ned: [f64; 3],
    pub accel_ned: [f64; 3],
}

impl RigidBody6Dof {
    /// Evaluates a point fixed to this body. Supply the displacement from the
    /// mass center in body axes, in meters, and the derivative of this same
    /// state at the instant of evaluation. Outputs are in m/s and m/s².
    ///
    /// # Errors
    /// Returns [SimError::QuaternionDegenerate] for a zero attitude quaternion
    /// and [SimError::NonFiniteState] for non-finite kinematics.
    pub fn point_state(
        &self,
        derivative: &StateDerivative,
        offset_b: [f64; 3],
    ) -> Result<PointState, SimError> {
        let offset_velocity = cross(self.omega_b, offset_b);
        let tangential = cross(derivative.omega_dot_b, offset_b);
        let centripetal = cross(self.omega_b, offset_velocity);
        // vel_dot_b differentiates the components in rotating body axes.
        let transport = cross(self.omega_b, self.vel_b);
        let vel_b = std::array::from_fn(|i| self.vel_b[i] + offset_velocity[i]);
        let accel_b = std::array::from_fn(|i| {
            derivative.vel_dot_b[i] + transport[i] + tangential[i] + centripetal[i]
        });
        Ok(PointState {
            vel_ned: body_to_ned(self.quat_nb, vel_b)?,
            accel_ned: body_to_ned(self.quat_nb, accel_b)?,
        })
    }
}
