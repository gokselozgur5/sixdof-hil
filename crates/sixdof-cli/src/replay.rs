//! Record and replay local controller decisions.

use sixdof_hil_proto::ack::Ack;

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
    /// The next record belongs to a different tick.
    UnmatchedTick {
        expected_tick: u64,
        found_tick: u64,
        expected_time_ns: u64,
        found_time_ns: u64,
    },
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
}

impl<C> LocalTranscript<C> {
    /// Starts an empty transcript.
    pub const fn new() -> Self {
        Self {
            records: Vec::new(),
        }
    }

    /// Returns the recorded decisions in simulation order.
    pub fn records(&self) -> &[LocalDecision<C>] {
        &self.records
    }

    /// Appends one accepted decision.
    pub fn push(&mut self, decision: LocalDecision<C>) {
        self.records.push(decision);
    }
}

fn replay_error(tick: u64, failure: ReplayFailure) -> ReplayError {
    ReplayError {
        last_completed_tick: tick,
        failure,
    }
}

fn duration_end(simulation: &crate::Simulation, duration_ns: u64) -> Result<u64, ReplayError> {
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
