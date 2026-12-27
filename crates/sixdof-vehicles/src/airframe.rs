//! Common airframe interface.

use sixdof_dynamics::{RigidBody6Dof, SimClock, SimError, Wrench};

/// A vehicle model that turns a state and a command into a body wrench.
pub trait VehicleAirframe {
    /// Input the model takes at each step.
    type Command: Copy;

    /// Computes the body-frame wrench for the given clock, state and command.
    ///
    /// # Errors
    /// Returns a simulation error when the model cannot produce a finite wrench.
    fn compute_wrench(
        &mut self,
        clock: SimClock,
        state: &RigidBody6Dof,
        cmd: Self::Command,
    ) -> Result<Wrench, SimError>;
}
