use serde::Serialize;

use crate::{replay_case, CaseManifest, CaseState, RunError, Scenario};

/// The recorded input and outcome of one batch case.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct CaseReport {
    pub manifest: CaseManifest,
    pub outcome: Result<CaseState, RunError>,
}

/// Runs cases independently and returns reports sorted by case index.
/// Cases with equal indices retain their input order.
pub fn run_batch(
    scenario: &Scenario,
    cases: impl IntoIterator<Item = CaseManifest>,
) -> Vec<CaseReport> {
    let mut reports: Vec<_> = cases
        .into_iter()
        .map(|manifest| CaseReport {
            manifest,
            outcome: replay_case(scenario, manifest),
        })
        .collect();
    reports.sort_by_key(|report| report.manifest.index);
    reports
}
