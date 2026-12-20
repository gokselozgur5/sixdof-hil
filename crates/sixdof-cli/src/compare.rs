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
