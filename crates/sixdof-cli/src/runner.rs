use sixdof_dynamics::SimError;
use sixdof_hil_proto::ack::Ack;

use crate::Simulation;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RunFailure {
    MissingAck,
    UnexpectedAck { received: u64 },
    Dynamics(SimError),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RunError {
    /// Tick of the retained state, or the starting tick if no step completed.
    pub last_completed_tick: u64,
    pub failure: RunFailure,
}

/// Applies an acknowledgment of the current tick before stepping the simulation.
pub fn step_acknowledged(simulation: &mut Simulation, ack: Option<Ack>) -> Result<(), RunError> {
    let tick = simulation.clock.tick;
    let failure = match ack {
        None => RunFailure::MissingAck,
        Some(ack) if ack.tick != tick => RunFailure::UnexpectedAck { received: ack.tick },
        Some(_) => match simulation.step() {
            Ok(()) => return Ok(()),
            Err(err) => RunFailure::Dynamics(err),
        },
    };
    Err(RunError {
        last_completed_tick: tick,
        failure,
    })
}
