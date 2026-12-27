use sixdof_cli::{
    compare_trials, CaseManifest, CaseReport, CaseState, CompareError, MetricDelta, MetricField,
    OmittedCase, RunError, RunFailure, SeedMismatch, TrialSide,
};

fn report(index: u64, seed: u64, time_ns: u64, north: f64) -> CaseReport {
    CaseReport {
        manifest: CaseManifest {
            index,
            seed,
            duration_ns: 200_000_000,
        },
        outcome: Ok(CaseState {
            tick: 2,
            time_ns,
            position_ned: [north, 0.0, 1.0],
            velocity_body: [0.5, 0.0, 0.0],
        }),
    }
}

#[test]
fn reports_changed_outcomes_and_metric_deltas_across_reordered_cases() {
    let baseline = [
        report(0, 11, 2_200_000_000, 0.0),
        report(1, 22, 2_300_000_000, 1.0),
        report(2, 33, 2_400_000_000, 2.0),
    ];
    let mut failed = report(1, 22, 2_300_000_000, 1.0);
    failed.outcome = Err(RunError {
        last_completed_tick: 1,
        failure: RunFailure::MissingAck,
    });
    let candidate = [
        report(2, 33, 2_450_000_000, 2.5),
        report(0, 11, 2_250_000_000, 0.0),
        failed.clone(),
    ];
    let comparison = compare_trials(&baseline, &candidate).unwrap();
    assert_eq!(comparison.outcome_changes[0].index, 1);
    assert_eq!(comparison.outcome_changes[0].candidate, failed.outcome);
    let fields: Vec<_> = comparison
        .metric_deltas
        .iter()
        .map(|delta| (delta.index, delta.field, delta.delta))
        .collect();
    assert_eq!(
        fields,
        [
            (0, MetricField::TimeNs, 50_000_000.0),
            (2, MetricField::TimeNs, 50_000_000.0),
            (2, MetricField::PositionNed(0), 0.5),
        ]
    );
}

#[test]
fn omitted_cases_and_seed_mismatches_stay_apart_from_metric_deltas() {
    let baseline = [
        report(0, 11, 2_200_000_000, 0.0),
        report(1, 22, 2_300_000_000, 1.0),
        report(2, 33, 2_400_000_000, 2.0),
    ];
    let candidate = [
        report(2, 33, 2_400_000_000, 2.5),
        report(1, 99, 2_300_000_000, 9.0),
    ];
    let comparison = compare_trials(&baseline, &candidate).unwrap();
    assert_eq!(
        comparison.omitted,
        [OmittedCase {
            index: 0,
            missing_from: TrialSide::Candidate,
        }]
    );
    assert_eq!(
        comparison.seed_mismatches,
        [SeedMismatch {
            index: 1,
            baseline_seed: 22,
            candidate_seed: 99,
        }]
    );
    assert!(comparison.outcome_changes.is_empty());
    assert_eq!(comparison.metric_deltas.len(), 1);
    assert_eq!(comparison.metric_deltas[0].index, 2);
    assert_eq!(
        comparison.metric_deltas[0].field,
        MetricField::PositionNed(0)
    );
    assert_eq!(comparison.metric_deltas[0].delta, 0.5);
}

#[test]
fn integer_time_deltas_are_exact_above_f64_integer_precision() {
    const LIMIT: u64 = 1 << 53;
    const EPOCH: u64 = 1_800_000_000_000_000_000;
    let baseline = [
        report(0, 11, LIMIT, 0.0),
        report(1, 22, EPOCH, 1.0),
        report(2, 33, LIMIT + 1, 2.0),
    ];
    let candidate = [
        report(0, 11, LIMIT + 1, 0.0),
        report(1, 22, EPOCH + 1_000_000, 1.0),
        report(2, 33, LIMIT, 2.0),
    ];
    let comparison = compare_trials(&baseline, &candidate).unwrap();
    let fields: Vec<_> = comparison
        .metric_deltas
        .iter()
        .map(|delta| (delta.index, delta.field, delta.delta))
        .collect();
    assert_eq!(
        fields,
        [
            (0, MetricField::TimeNs, 1.0),
            (1, MetricField::TimeNs, 1_000_000.0),
            (2, MetricField::TimeNs, -1.0),
        ]
    );
}

#[test]
fn integer_tick_deltas_are_exact_above_f64_integer_precision() {
    const LIMIT: u64 = 1 << 53;
    let mut baseline = report(0, 11, LIMIT, 0.0);
    baseline.outcome.as_mut().unwrap().tick = LIMIT + 1;
    let mut candidate = report(0, 11, LIMIT + 1, 2.0);
    candidate.outcome.as_mut().unwrap().tick = LIMIT;
    let comparison = compare_trials(&[baseline], &[candidate]).unwrap();
    let fields: Vec<_> = comparison
        .metric_deltas
        .iter()
        .map(|delta| (delta.index, delta.field, delta.delta))
        .collect();
    assert_eq!(
        fields,
        [
            (0, MetricField::Tick, -1.0),
            (0, MetricField::TimeNs, 1.0),
            (0, MetricField::PositionNed(0), 2.0),
        ]
    );
}

#[test]
fn each_metric_delta_records_its_own_field_axis_and_both_values() {
    let mut baseline = report(0, 11, 2_200_000_000, 0.0);
    *baseline.outcome.as_mut().unwrap() = CaseState {
        tick: 2,
        time_ns: 2_200_000_000,
        position_ned: [1.0, 2.0, 3.0],
        velocity_body: [4.0, 5.0, 6.0],
    };
    let mut candidate = report(0, 11, 2_200_000_000, 0.0);
    *candidate.outcome.as_mut().unwrap() = CaseState {
        tick: 5,
        time_ns: 2_500_000_000,
        position_ned: [1.5, 2.25, 3.125],
        velocity_body: [6.0, 9.0, 14.0],
    };
    let comparison = compare_trials(&[baseline], &[candidate]).unwrap();
    use MetricField::{PositionNed, Tick, TimeNs, VelocityBody};
    let expected = [
        (Tick, 2.0, 5.0, 3.0),
        (TimeNs, 2_200_000_000.0, 2_500_000_000.0, 300_000_000.0),
        (PositionNed(0), 1.0, 1.5, 0.5),
        (VelocityBody(0), 4.0, 6.0, 2.0),
        (PositionNed(1), 2.0, 2.25, 0.25),
        (VelocityBody(1), 5.0, 9.0, 4.0),
        (PositionNed(2), 3.0, 3.125, 0.125),
        (VelocityBody(2), 6.0, 14.0, 8.0),
    ]
    .map(|(field, baseline, candidate, delta)| MetricDelta {
        index: 0,
        field,
        baseline,
        candidate,
        delta,
    });
    assert_eq!(comparison.metric_deltas, expected);
    assert!(comparison.outcome_changes.is_empty());
    assert!(comparison.omitted.is_empty());
    assert!(comparison.seed_mismatches.is_empty());
}

#[test]
fn cases_missing_from_the_baseline_are_reported() {
    let r = |index, seed| report(index, seed, 2_200_000_000, 0.0);
    let baseline = [r(0, 11), r(1, 22)];
    let candidate = [r(5, 55), r(0, 11), r(3, 33)];
    let comparison = compare_trials(&baseline, &candidate).unwrap();
    let omitted = |index, missing_from| OmittedCase {
        index,
        missing_from,
    };
    assert_eq!(
        comparison.omitted,
        [
            omitted(1, TrialSide::Candidate),
            omitted(3, TrialSide::Baseline),
            omitted(5, TrialSide::Baseline),
        ]
    );
    assert!(comparison.metric_deltas.is_empty());
    assert!(comparison.outcome_changes.is_empty());
    assert!(comparison.seed_mismatches.is_empty());
}

#[test]
fn a_repeated_case_index_is_refused_on_either_side() {
    let case = report(2, 33, 2_200_000_000, 0.0);
    let once = [case.clone()];
    let twice = [case.clone(), case];
    assert_eq!(
        compare_trials(&twice, &once),
        Err(CompareError::DuplicateIndex {
            index: 2,
            side: TrialSide::Baseline,
        })
    );
    assert_eq!(
        compare_trials(&once, &twice),
        Err(CompareError::DuplicateIndex {
            index: 2,
            side: TrialSide::Candidate,
        })
    );
}
