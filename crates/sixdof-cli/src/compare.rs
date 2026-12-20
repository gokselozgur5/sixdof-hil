use crate::{CaseState, RunError};

/// Which trial matrix is missing a case identity.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TrialSide {
    Baseline,
    Candidate,
}

/// Failure to compare two trial matrices.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CompareError {
    DuplicateIndex { index: u64, side: TrialSide },
}

/// A case present in only one matrix.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct OmittedCase {
    pub index: u64,
    pub missing_from: TrialSide,
}

/// Same case index recorded with different seeds.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SeedMismatch {
    pub index: u64,
    pub baseline_seed: u64,
    pub candidate_seed: u64,
}

/// Outcome kind or failure that changed for a matched case.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct OutcomeChange {
    pub index: u64,
    pub baseline: Result<CaseState, RunError>,
    pub candidate: Result<CaseState, RunError>,
}

/// Named metric field on a successful case state.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MetricField {
    Tick,
    TimeNs,
    PositionNed(u8),
    VelocityBody(u8),
}

/// Numerical change on one metric of a matched successful case.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MetricDelta {
    pub index: u64,
    pub field: MetricField,
    pub baseline: f64,
    pub candidate: f64,
    pub delta: f64,
}
