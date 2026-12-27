//! Common airframe interface and the models that implement it.

use crate::{contact_wrench, GearContact, GearError};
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

/// Landing gear as an airframe model; it takes no command.
///
/// The wrench is that of [`contact_wrench`], about the body origin.
#[derive(Clone, Debug, PartialEq)]
pub struct GearAirframe {
    contacts: Vec<GearContact>,
}

impl GearAirframe {
    /// Creates a model from its contact points; an empty list carries no load.
    pub fn new(contacts: Vec<GearContact>) -> Self {
        Self { contacts }
    }
}

impl VehicleAirframe for GearAirframe {
    type Command = ();

    fn compute_wrench(
        &mut self,
        _clock: SimClock,
        state: &RigidBody6Dof,
        _cmd: Self::Command,
    ) -> Result<Wrench, SimError> {
        contact_wrench(&self.contacts, state).map_err(|error| match error {
            GearError::Dynamics(inner) => inner,
            // Contact evaluation returns only dynamics errors.
            _ => SimError::NonFiniteState,
        })
    }
}
