use sixdof_dynamics::SimError;
use sixdof_hil_proto::ack::Ack;

use crate::Simulation;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RunFailure {
    UnalignedDuration,
    ClockOverflow,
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

/// Runs for an additional duration in nanoseconds. The duration must be a
/// whole number of steps. After a failure, pass the remaining duration to retry.
pub fn run(
    simulation: &mut Simulation,
    duration_ns: u64,
    mut acknowledge: impl FnMut(u64) -> Option<Ack>,
) -> Result<(), RunError> {
    let clock = simulation.clock;
    let at_start = |failure| RunError {
        last_completed_tick: clock.tick,
        failure,
    };
    if duration_ns.checked_rem(clock.dt_ns) != Some(0) {
        return Err(at_start(RunFailure::UnalignedDuration));
    }
    let end = clock
        .time_ns
        .checked_add(duration_ns)
        .filter(|_| clock.tick.checked_add(duration_ns / clock.dt_ns).is_some())
        .ok_or_else(|| at_start(RunFailure::ClockOverflow))?;
    while simulation.clock.time_ns < end {
        let ack = acknowledge(simulation.clock.tick);
        step_acknowledged(simulation, ack)?;
    }
    Ok(())
}
