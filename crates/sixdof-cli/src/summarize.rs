use std::collections::BTreeMap;

use crate::{CaseManifest, CaseReport, CaseState, MetricField, RunFailure};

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

impl std::fmt::Display for SummarizeError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::DuplicateIndex { index } => write!(f, "duplicate case index {index}"),
            Self::Overlap { index } => {
                write!(f, "case index {index} is both reported and missing")
            }
            Self::NonFiniteMetric { index } => {
                write!(f, "non-finite metric in case index {index}")
            }
        }
    }
}

impl std::error::Error for SummarizeError {}

/// An extremum tied to the case that produced it.
/// For `Tick` and `TimeNs` the case is chosen by the integer, not by the rounded `value`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LinkedExtremum {
    pub value: f64,
    pub index: u64,
    pub seed: u64,
}

/// Counts, extrema and nearest-rank quantiles for one metric field.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MetricSummary {
    pub field: MetricField,
    pub sample_count: u64,
    pub denominator: u64,
    pub min: Option<LinkedExtremum>,
    pub max: Option<LinkedExtremum>,
    pub p50: Option<f64>,
    pub p95: Option<f64>,
}

/// Aggregated outcomes for one offline trial matrix.
#[derive(Clone, Debug, PartialEq)]
pub struct TrialSummary {
    pub trial_count: u64,
    pub success_count: u64,
    pub failed_count: u64,
    pub missing_count: u64,
    pub by_reason_and_seed: Vec<ReasonSeedCount>,
    pub metrics: Vec<MetricSummary>,
}

fn index_reports(reports: &[CaseReport]) -> Result<BTreeMap<u64, &CaseReport>, SummarizeError> {
    let mut indexed = BTreeMap::new();
    for report in reports {
        let index = report.manifest.index;
        if indexed.insert(index, report).is_some() {
            return Err(SummarizeError::DuplicateIndex { index });
        }
    }
    Ok(indexed)
}

fn index_missing(
    missing: &[CaseManifest],
    reports: &BTreeMap<u64, &CaseReport>,
) -> Result<BTreeMap<u64, CaseManifest>, SummarizeError> {
    let mut indexed = BTreeMap::new();
    for manifest in missing {
        let index = manifest.index;
        if reports.contains_key(&index) {
            return Err(SummarizeError::Overlap { index });
        }
        if indexed.insert(index, *manifest).is_some() {
            return Err(SummarizeError::DuplicateIndex { index });
        }
    }
    Ok(indexed)
}

fn count_reasons(
    reports: &BTreeMap<u64, &CaseReport>,
    missing: &BTreeMap<u64, CaseManifest>,
) -> Vec<ReasonSeedCount> {
    let mut counts = BTreeMap::new();
    for report in reports.values() {
        let reason = match report.outcome {
            Ok(_) => OutcomeReason::Success,
            Err(error) => OutcomeReason::from_failure(error.failure),
        };
        *counts.entry((reason, report.manifest.seed)).or_insert(0) += 1;
    }
    for manifest in missing.values() {
        *counts
            .entry((OutcomeReason::Missing, manifest.seed))
            .or_insert(0) += 1;
    }
    counts
        .into_iter()
        .map(|((reason, seed), count)| ReasonSeedCount {
            reason,
            seed,
            count,
        })
        .collect()
}

const METRIC_FIELDS: [MetricField; 8] = [
    MetricField::Tick,
    MetricField::TimeNs,
    MetricField::PositionNed(0),
    MetricField::PositionNed(1),
    MetricField::PositionNed(2),
    MetricField::VelocityBody(0),
    MetricField::VelocityBody(1),
    MetricField::VelocityBody(2),
];

fn metric_value(state: &CaseState, field: MetricField) -> f64 {
    match field {
        MetricField::Tick => state.tick as f64,
        MetricField::TimeNs => state.time_ns as f64,
        MetricField::PositionNed(axis) => state.position_ned[axis as usize],
        MetricField::VelocityBody(axis) => state.velocity_body[axis as usize],
    }
}

fn metric_integer(state: &CaseState, field: MetricField) -> u64 {
    match field {
        MetricField::Tick => state.tick,
        MetricField::TimeNs => state.time_ns,
        MetricField::PositionNed(_) | MetricField::VelocityBody(_) => 0,
    }
}

#[derive(Clone, Copy)]
struct Sample {
    value: f64,
    exact: u64,
    index: u64,
    seed: u64,
}

fn collect_samples(
    reports: &BTreeMap<u64, &CaseReport>,
    field: MetricField,
) -> Result<Vec<Sample>, SummarizeError> {
    let mut samples = Vec::new();
    for report in reports.values() {
        let Ok(state) = report.outcome else {
            continue;
        };
        let value = metric_value(&state, field);
        if !value.is_finite() {
            return Err(SummarizeError::NonFiniteMetric {
                index: report.manifest.index,
            });
        }
        samples.push(Sample {
            value,
            exact: metric_integer(&state, field),
            index: report.manifest.index,
            seed: report.manifest.seed,
        });
    }
    samples.sort_by(|left, right| {
        left.value
            .total_cmp(&right.value)
            .then(left.exact.cmp(&right.exact))
            .then(left.index.cmp(&right.index))
    });
    Ok(samples)
}

fn linked(sample: Sample) -> LinkedExtremum {
    LinkedExtremum {
        value: sample.value,
        index: sample.index,
        seed: sample.seed,
    }
}

fn nearest_rank(sorted: &[Sample], percentile: usize) -> Option<f64> {
    if sorted.is_empty() {
        return None;
    }
    let rank = (percentile * sorted.len()).div_ceil(100).max(1);
    Some(sorted[rank - 1].value)
}

fn summarize_metric(
    reports: &BTreeMap<u64, &CaseReport>,
    field: MetricField,
    denominator: u64,
) -> Result<MetricSummary, SummarizeError> {
    let samples = collect_samples(reports, field)?;
    Ok(MetricSummary {
        field,
        sample_count: samples.len() as u64,
        denominator,
        min: samples.first().copied().map(linked),
        max: samples.last().copied().map(linked),
        p50: nearest_rank(&samples, 50),
        p95: nearest_rank(&samples, 95),
    })
}

/// Aggregates trial outcomes by reason and seed.
/// Failed and missing runs stay in the denominator of every metric.
/// A matrix without any case is summarized with every count and every denominator 0.
pub fn summarize_trials(
    reports: &[CaseReport],
    missing: &[CaseManifest],
) -> Result<TrialSummary, SummarizeError> {
    let reports = index_reports(reports)?;
    let missing = index_missing(missing, &reports)?;
    let success_count = reports
        .values()
        .filter(|report| report.outcome.is_ok())
        .count() as u64;
    let failed_count = reports.len() as u64 - success_count;
    let missing_count = missing.len() as u64;
    let trial_count = reports.len() as u64 + missing_count;
    let mut metrics = Vec::with_capacity(METRIC_FIELDS.len());
    for field in METRIC_FIELDS {
        metrics.push(summarize_metric(&reports, field, trial_count)?);
    }
    Ok(TrialSummary {
        trial_count,
        success_count,
        failed_count,
        missing_count,
        by_reason_and_seed: count_reasons(&reports, &missing),
        metrics,
    })
}
