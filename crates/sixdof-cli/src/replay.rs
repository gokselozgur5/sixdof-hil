//! Record and replay local controller decisions.

use sixdof_hil_proto::ack::Ack;

use crate::{ControllerAdapter, Simulation};

/// One accepted local controller decision.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct LocalDecision<C> {
    /// Simulation tick when the input was accepted.
    pub tick: u64,
    /// Simulation time in nanoseconds at that tick.
    pub time_ns: u64,
    /// Controller input accepted for the tick.
    pub input: C,
    /// Matching acknowledgment that released the input.
    pub ack: Ack,
}

/// Failure while recording or replaying a local transcript.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ReplayFailure {
    /// The duration is not a whole number of clock steps.
    UnalignedDuration,
    /// The duration exceeds the simulation clock range.
    ClockOverflow,
    /// No record exists for the current tick.
    MissingRecord {
        tick: u64,
        expected_time_ns: u64,
        found_time_ns: u64,
    },
    /// The next record or its acknowledgment belongs to a different tick or time.
    UnmatchedTick {
        expected_tick: u64,
        found_tick: u64,
        expected_time_ns: u64,
        found_time_ns: u64,
    },
    /// The transcript holds records past the requested duration.
    UnusedRecords { remaining: usize },
    /// The local lockstep exchange failed.
    Adapter(crate::AdapterError),
}

/// Replay error that retains the last completed simulation tick.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ReplayError {
    pub last_completed_tick: u64,
    pub failure: ReplayFailure,
}

/// Ordered transcript of accepted local controller decisions.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct LocalTranscript<C> {
    records: Vec<LocalDecision<C>>,
    /// Simulation time after the last recorded step, if it is known.
    end_time_ns: Option<u64>,
}

impl<C> LocalTranscript<C> {
    /// Starts an empty transcript.
    pub const fn new() -> Self {
        Self {
            records: Vec::new(),
            end_time_ns: None,
        }
    }

    /// Returns the recorded decisions in simulation order.
    pub fn records(&self) -> &[LocalDecision<C>] {
        &self.records
    }

    /// Appends one accepted decision.
    pub fn push(&mut self, decision: LocalDecision<C>) {
        self.records.push(decision);
        self.end_time_ns = None;
    }
}

fn replay_error(tick: u64, failure: ReplayFailure) -> ReplayError {
    ReplayError {
        last_completed_tick: tick,
        failure,
    }
}

fn duration_end(simulation: &Simulation, duration_ns: u64) -> Result<u64, ReplayError> {
    let clock = simulation.clock;
    if duration_ns.checked_rem(clock.dt_ns) != Some(0) {
        return Err(replay_error(clock.tick, ReplayFailure::UnalignedDuration));
    }
    clock
        .time_ns
        .checked_add(duration_ns)
        .filter(|_| clock.tick.checked_add(duration_ns / clock.dt_ns).is_some())
        .ok_or_else(|| replay_error(clock.tick, ReplayFailure::ClockOverflow))
}

/// Runs a local controller and records each accepted decision.
///
/// An acknowledgment for another tick stops the run with `UnmatchedTick`.
pub fn record_local<C: Clone>(
    simulation: &mut Simulation,
    adapter: &mut ControllerAdapter<C>,
    duration_ns: u64,
    mut decide: impl FnMut(u64) -> C,
    mut acknowledge: impl FnMut(u64) -> Option<Ack>,
) -> Result<LocalTranscript<C>, ReplayError> {
    let end = duration_end(simulation, duration_ns)?;
    let mut transcript = LocalTranscript::new();
    while simulation.clock.time_ns < end {
        let tick = simulation.clock.tick;
        let time_ns = simulation.clock.time_ns;
        let input = decide(tick);
        adapter
            .issue(input.clone())
            .map_err(|error| replay_error(tick, ReplayFailure::Adapter(error)))?;
        let ack = acknowledge(tick);
        if let Some(reply) = ack.filter(|reply| reply.tick != tick) {
            return Err(replay_error(
                tick,
                ReplayFailure::UnmatchedTick {
                    expected_tick: tick,
                    found_tick: reply.tick,
                    expected_time_ns: time_ns,
                    found_time_ns: time_ns,
                },
            ));
        }
        let released = adapter
            .complete_step(simulation, ack)
            .map_err(|error| replay_error(tick, ReplayFailure::Adapter(error)))?;
        let (Some(input), Some(ack)) = (released, ack) else {
            return Err(replay_error(
                tick,
                ReplayFailure::UnmatchedTick {
                    expected_tick: tick,
                    found_tick: ack.map(|reply| reply.tick).unwrap_or(tick),
                    expected_time_ns: time_ns,
                    found_time_ns: time_ns,
                },
            ));
        };
        transcript.push(LocalDecision {
            tick,
            time_ns,
            input,
            ack,
        });
    }
    transcript.end_time_ns = Some(simulation.clock.time_ns);
    Ok(transcript)
}

/// Replays recorded decisions without calling a controller.
///
/// The duration must consume the whole transcript.
pub fn replay_local<C: Clone>(
    simulation: &mut Simulation,
    adapter: &mut ControllerAdapter<C>,
    duration_ns: u64,
    transcript: &LocalTranscript<C>,
) -> Result<(), ReplayError> {
    let end = duration_end(simulation, duration_ns)?;
    let mut index = 0;
    while simulation.clock.time_ns < end {
        let tick = simulation.clock.tick;
        let expected_time_ns = simulation.clock.time_ns;
        let Some(decision) = transcript.records.get(index) else {
            let found_time_ns = transcript
                .records
                .last()
                .map(|record| record.time_ns)
                .unwrap_or(expected_time_ns);
            return Err(replay_error(
                tick,
                ReplayFailure::MissingRecord {
                    tick,
                    expected_time_ns,
                    found_time_ns,
                },
            ));
        };
        if decision.tick != tick || decision.time_ns != expected_time_ns {
            return Err(replay_error(
                tick,
                ReplayFailure::UnmatchedTick {
                    expected_tick: tick,
                    found_tick: decision.tick,
                    expected_time_ns,
                    found_time_ns: decision.time_ns,
                },
            ));
        }
        if decision.ack.tick != tick {
            return Err(replay_error(
                tick,
                ReplayFailure::UnmatchedTick {
                    expected_tick: tick,
                    found_tick: decision.ack.tick,
                    expected_time_ns,
                    found_time_ns: decision.time_ns,
                },
            ));
        }
        adapter
            .issue(decision.input.clone())
            .map_err(|error| replay_error(tick, ReplayFailure::Adapter(error)))?;
        adapter
            .complete_step(simulation, Some(decision.ack))
            .map_err(|error| replay_error(tick, ReplayFailure::Adapter(error)))?;
        index += 1;
    }
    let remaining = transcript.records.len() - index;
    if remaining > 0 {
        return Err(replay_error(
            simulation.clock.tick,
            ReplayFailure::UnusedRecords { remaining },
        ));
    }
    let tick = simulation.clock.tick;
    let expected_time_ns = simulation.clock.time_ns;
    if let Some(found_time_ns) = transcript.end_time_ns {
        if found_time_ns != expected_time_ns {
            return Err(replay_error(
                tick,
                ReplayFailure::UnmatchedTick {
                    expected_tick: tick,
                    found_tick: tick,
                    expected_time_ns,
                    found_time_ns,
                },
            ));
        }
    }
    Ok(())
}

impl std::fmt::Display for ReplayFailure {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match *self {
            ReplayFailure::UnalignedDuration => {
                f.write_str("duration must be a multiple of a positive clock step")
            }
            ReplayFailure::ClockOverflow => f.write_str("duration exceeds the simulation clock range"),
            ReplayFailure::MissingRecord {
                tick,
                expected_time_ns,
                found_time_ns,
            } => write!(
                f,
                "missing record at tick {tick}: expected {expected_time_ns} ns, found {found_time_ns} ns"
            ),
            ReplayFailure::UnmatchedTick {
                expected_tick,
                found_tick,
                expected_time_ns,
                found_time_ns,
            } => write!(
                f,
                "unmatched tick {expected_tick} (found {found_tick}): expected {expected_time_ns} ns, found {found_time_ns} ns"
            ),
            ReplayFailure::UnusedRecords { remaining } => {
                write!(f, "{remaining} unused records after the requested duration")
            }
            ReplayFailure::Adapter(error) => write!(f, "{}", error.failure),
        }
    }
}

impl std::error::Error for ReplayFailure {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            // The failure text is already part of this message, so skip to its cause.
            Self::Adapter(error) => std::error::Error::source(error),
            _ => None,
        }
    }
}

impl std::fmt::Display for ReplayError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let tick = self.last_completed_tick;
        write!(f, "last completed tick {tick}: {}", self.failure)
    }
}

impl std::error::Error for ReplayError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        std::error::Error::source(&self.failure)
    }
}
