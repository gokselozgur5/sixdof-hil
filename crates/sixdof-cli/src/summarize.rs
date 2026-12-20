use crate::RunFailure;

/// Outcome class used when grouping trials by reason and seed.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum OutcomeReason {
    Success,
    UnalignedDuration,
    ClockOverflow,
    MissingAck,
    UnexpectedAck,
    Dynamics,
    Missing,
}

impl OutcomeReason {
    pub(crate) fn from_failure(failure: RunFailure) -> Self {
        match failure {
            RunFailure::UnalignedDuration => Self::UnalignedDuration,
            RunFailure::ClockOverflow => Self::ClockOverflow,
            RunFailure::MissingAck => Self::MissingAck,
            RunFailure::UnexpectedAck { .. } => Self::UnexpectedAck,
            RunFailure::Dynamics(_) => Self::Dynamics,
        }
    }
}

/// Trial count for one outcome reason and seed pair.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ReasonSeedCount {
    pub reason: OutcomeReason,
    pub seed: u64,
    pub count: u64,
}

/// Failure to summarize a trial matrix.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SummarizeError {
    DuplicateIndex { index: u64 },
    Overlap { index: u64 },
    NonFiniteMetric { index: u64 },
}
