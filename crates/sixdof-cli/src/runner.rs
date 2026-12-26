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

impl std::fmt::Display for RunFailure {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::UnalignedDuration => {
                f.write_str("duration must be a multiple of a positive clock step")
            }
            Self::ClockOverflow => f.write_str("duration exceeds the simulation clock range"),
            Self::MissingAck => f.write_str("missing acknowledgment"),
            Self::UnexpectedAck { received } => {
                write!(f, "unexpected acknowledgment for tick {received}")
            }
            Self::Dynamics(err) => write!(f, "dynamics transition failed: {err}"),
        }
    }
}

impl std::error::Error for RunFailure {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Dynamics(error) => Some(error),
            Self::UnalignedDuration
            | Self::ClockOverflow
            | Self::MissingAck
            | Self::UnexpectedAck { .. } => None,
        }
    }
}

impl std::fmt::Display for RunError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let tick = self.last_completed_tick;
        write!(f, "last completed tick {tick}: {}", self.failure)
    }
}

impl std::error::Error for RunError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match &self.failure {
            RunFailure::Dynamics(error) => Some(error),
            RunFailure::UnalignedDuration
            | RunFailure::ClockOverflow
            | RunFailure::MissingAck
            | RunFailure::UnexpectedAck { .. } => None,
        }
    }
}

impl serde::Serialize for RunError {
    fn serialize<S: serde::Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        use serde::ser::SerializeStruct;

        let mut fields = serializer.serialize_struct(
            "RunError",
            match self.failure {
                RunFailure::UnexpectedAck { .. } | RunFailure::Dynamics(_) => 3,
                _ => 2,
            },
        )?;
        fields.serialize_field("last_completed_tick", &self.last_completed_tick)?;
        let kind = match self.failure {
            RunFailure::UnalignedDuration => "unaligned_duration",
            RunFailure::ClockOverflow => "clock_overflow",
            RunFailure::MissingAck => "missing_ack",
            RunFailure::UnexpectedAck { .. } => "unexpected_ack",
            RunFailure::Dynamics(_) => "dynamics",
        };
        fields.serialize_field("kind", kind)?;
        match self.failure {
            RunFailure::UnexpectedAck { received } => {
                fields.serialize_field("received", &received)?;
            }
            RunFailure::Dynamics(error) => {
                fields.serialize_field("detail", &format!("{error:?}"))?;
            }
            _ => {}
        }
        fields.end()
    }
}
