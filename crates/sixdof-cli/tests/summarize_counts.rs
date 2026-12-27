use sixdof_cli::{
    summarize_trials, CaseManifest, CaseReport, CaseState, MetricField, MetricSummary,
    OutcomeReason, ReasonSeedCount, RunError, RunFailure,
};
use sixdof_dynamics::SimError;

const SUCCESS: CaseState = CaseState {
    tick: 2,
    time_ns: 200_000_000,
    position_ned: [1.0, 0.0, 0.0],
    velocity_body: [0.5, 0.0, 0.0],
};

fn manifest(index: u64, seed: u64) -> CaseManifest {
    CaseManifest {
        index,
        seed,
        duration_ns: 200_000_000,
    }
}

fn failure(failure: RunFailure) -> RunError {
    RunError {
        last_completed_tick: 1,
        failure,
    }
}

#[test]
fn a_matrix_without_a_successful_case_has_empty_metrics() {
    let reports = [CaseReport {
        manifest: manifest(0, 7),
        outcome: Err(failure(RunFailure::MissingAck)),
    }];
    let summary = summarize_trials(&reports, &[manifest(1, 7)]).unwrap();
    assert_eq!(summary.trial_count, 2);
    assert_eq!(summary.success_count, 0);
    assert_eq!(summary.failed_count, 1);
    assert_eq!(summary.missing_count, 1);
    assert_eq!(summary.metrics.len(), 8);
    let axes = (0..3).flat_map(|i| [MetricField::PositionNed(i), MetricField::VelocityBody(i)]);
    for field in [MetricField::Tick, MetricField::TimeNs]
        .into_iter()
        .chain(axes)
    {
        let metric = summary.metrics.iter().find(|metric| metric.field == field);
        let empty = MetricSummary {
            field,
            sample_count: 0,
            denominator: 2,
            min: None,
            max: None,
            p50: None,
            p95: None,
        };
        assert_eq!(metric, Some(&empty), "{field:?}");
    }
}

#[test]
fn every_reason_is_counted_for_its_own_seed() {
    let fail = |kind| Err(failure(kind));
    let cases = [
        (7, Ok(SUCCESS)),
        (7, Ok(SUCCESS)),
        (8, Ok(SUCCESS)),
        (7, fail(RunFailure::UnalignedDuration)),
        (7, fail(RunFailure::ClockOverflow)),
        (7, fail(RunFailure::MissingAck)),
        (7, fail(RunFailure::UnexpectedAck { received: 9 })),
        (7, fail(RunFailure::Dynamics(SimError::NonFiniteState))),
    ];
    let reports: Vec<_> = (0..)
        .zip(cases)
        .map(|(index, (seed, outcome))| CaseReport {
            manifest: manifest(index, seed),
            outcome,
        })
        .collect();
    let summary = summarize_trials(&reports, &[manifest(8, 7), manifest(9, 7)]).unwrap();
    assert_eq!(summary.trial_count, 10);
    assert_eq!(summary.success_count, 3);
    assert_eq!(summary.failed_count, 5);
    assert_eq!(summary.missing_count, 2);
    assert_eq!(summary.by_reason_and_seed.len(), 8);
    for (reason, seed, count) in [
        (OutcomeReason::Success, 7, 2),
        (OutcomeReason::Success, 8, 1),
        (OutcomeReason::UnalignedDuration, 7, 1),
        (OutcomeReason::ClockOverflow, 7, 1),
        (OutcomeReason::MissingAck, 7, 1),
        (OutcomeReason::UnexpectedAck, 7, 1),
        (OutcomeReason::Dynamics, 7, 1),
        (OutcomeReason::Missing, 7, 2),
    ] {
        let row = ReasonSeedCount {
            reason,
            seed,
            count,
        };
        assert!(summary.by_reason_and_seed.contains(&row), "{row:?}");
    }
}
