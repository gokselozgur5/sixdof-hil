use std::collections::BTreeMap;

use crate::{CaseReport, CaseState, RunError};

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

impl std::fmt::Display for CompareError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::DuplicateIndex { index, side } => {
                let matrix = match side {
                    TrialSide::Baseline => "baseline",
                    TrialSide::Candidate => "candidate",
                };
                write!(f, "duplicate case index {index} in {matrix} matrix")
            }
        }
    }
}

impl std::error::Error for CompareError {}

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
///
/// For the integer fields (`Tick`, `TimeNs`), `baseline` and `candidate` are
/// the nearest `f64` values and `delta` comes from the integers.
/// For a position or a velocity, `delta` is the `f64` difference of the two
/// values, which is infinite when that difference is out of range.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MetricDelta {
    pub index: u64,
    pub field: MetricField,
    pub baseline: f64,
    pub candidate: f64,
    pub delta: f64,
}

/// Comparison of two offline trial matrices keyed by case index.
#[derive(Clone, Debug, PartialEq)]
pub struct TrialComparison {
    pub outcome_changes: Vec<OutcomeChange>,
    pub metric_deltas: Vec<MetricDelta>,
    pub omitted: Vec<OmittedCase>,
    pub seed_mismatches: Vec<SeedMismatch>,
}

fn index_reports(
    reports: &[CaseReport],
    side: TrialSide,
) -> Result<BTreeMap<u64, &CaseReport>, CompareError> {
    let mut indexed = BTreeMap::new();
    for report in reports {
        let index = report.manifest.index;
        if indexed.insert(index, report).is_some() {
            return Err(CompareError::DuplicateIndex { index, side });
        }
    }
    Ok(indexed)
}

fn push_delta(
    deltas: &mut Vec<MetricDelta>,
    index: u64,
    field: MetricField,
    baseline: f64,
    candidate: f64,
) {
    if baseline != candidate {
        deltas.push(MetricDelta {
            index,
            field,
            baseline,
            candidate,
            delta: candidate - baseline,
        });
    }
}

fn push_integer_delta(
    deltas: &mut Vec<MetricDelta>,
    index: u64,
    field: MetricField,
    baseline: u64,
    candidate: u64,
) {
    if baseline != candidate {
        deltas.push(MetricDelta {
            index,
            field,
            baseline: baseline as f64,
            candidate: candidate as f64,
            delta: (i128::from(candidate) - i128::from(baseline)) as f64,
        });
    }
}

/// Compares two trial matrices by stable case index.
pub fn compare_trials(
    baseline: &[CaseReport],
    candidate: &[CaseReport],
) -> Result<TrialComparison, CompareError> {
    let baseline = index_reports(baseline, TrialSide::Baseline)?;
    let candidate = index_reports(candidate, TrialSide::Candidate)?;
    let mut omitted = Vec::new();
    let mut seed_mismatches = Vec::new();
    let mut outcome_changes = Vec::new();
    let mut metric_deltas = Vec::new();
    for (&index, report) in &baseline {
        match candidate.get(&index) {
            None => omitted.push(OmittedCase {
                index,
                missing_from: TrialSide::Candidate,
            }),
            Some(other) if other.manifest.seed != report.manifest.seed => {
                seed_mismatches.push(SeedMismatch {
                    index,
                    baseline_seed: report.manifest.seed,
                    candidate_seed: other.manifest.seed,
                });
            }
            Some(other) => match (report.outcome, other.outcome) {
                (Ok(baseline_state), Ok(candidate_state)) => {
                    push_integer_delta(
                        &mut metric_deltas,
                        index,
                        MetricField::Tick,
                        baseline_state.tick,
                        candidate_state.tick,
                    );
                    push_integer_delta(
                        &mut metric_deltas,
                        index,
                        MetricField::TimeNs,
                        baseline_state.time_ns,
                        candidate_state.time_ns,
                    );
                    for axis in 0..3 {
                        push_delta(
                            &mut metric_deltas,
                            index,
                            MetricField::PositionNed(axis),
                            baseline_state.position_ned[axis as usize],
                            candidate_state.position_ned[axis as usize],
                        );
                        push_delta(
                            &mut metric_deltas,
                            index,
                            MetricField::VelocityBody(axis),
                            baseline_state.velocity_body[axis as usize],
                            candidate_state.velocity_body[axis as usize],
                        );
                    }
                }
                (baseline_outcome, candidate_outcome) if baseline_outcome != candidate_outcome => {
                    outcome_changes.push(OutcomeChange {
                        index,
                        baseline: baseline_outcome,
                        candidate: candidate_outcome,
                    });
                }
                _ => {}
            },
        }
    }
    for &index in candidate.keys() {
        if !baseline.contains_key(&index) {
            omitted.push(OmittedCase {
                index,
                missing_from: TrialSide::Baseline,
            });
        }
    }
    Ok(TrialComparison {
        outcome_changes,
        metric_deltas,
        omitted,
        seed_mismatches,
    })
}
