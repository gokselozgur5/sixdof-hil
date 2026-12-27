use sixdof_cli::{
    summarize_trials, CaseManifest, CaseReport, CaseState, LinkedExtremum, MetricField,
    OutcomeReason, RunError, RunFailure, SummarizeError,
};

fn report(index: u64, seed: u64, north: f64) -> CaseReport {
    CaseReport {
        manifest: CaseManifest {
            index,
            seed,
            duration_ns: 200_000_000,
        },
        outcome: Ok(CaseState {
            tick: 2,
            time_ns: 2_200_000_000,
            position_ned: [north, 0.0, 1.0],
            velocity_body: [0.5, 0.0, 0.0],
        }),
    }
}

#[test]
fn counts_extrema_and_quantiles_match_a_manually_sorted_fixture() {
    let reports = [
        report(2, 33, 4.0),
        report(0, 11, 1.0),
        report(4, 55, 10.0),
        report(1, 22, 2.0),
        report(3, 44, 3.0),
    ];
    let summary = summarize_trials(&reports, &[]).unwrap();
    assert_eq!(summary.trial_count, 5);
    assert_eq!(summary.success_count, 5);
    assert_eq!(summary.by_reason_and_seed.len(), 5);
    assert_eq!(summary.by_reason_and_seed[0].reason, OutcomeReason::Success);
    assert_eq!(summary.by_reason_and_seed[0].seed, 11);

    let north = summary
        .metrics
        .iter()
        .find(|metric| metric.field == MetricField::PositionNed(0))
        .unwrap();
    let mut sorted = [1.0, 2.0, 3.0, 4.0, 10.0];
    sorted.sort_by(f64::total_cmp);
    assert_eq!(north.sample_count, 5);
    assert_eq!(north.denominator, 5);
    assert_eq!(north.min.unwrap().value, sorted[0]);
    assert_eq!(north.max.unwrap().value, sorted[4]);
    assert_eq!(north.p50, Some(sorted[2]));
    assert_eq!(north.p95, Some(sorted[4]));
    assert_eq!(
        north.min,
        Some(LinkedExtremum {
            value: 1.0,
            index: 0,
            seed: 11,
        })
    );
}

#[test]
fn failed_and_missing_runs_stay_in_the_denominator() {
    let mut failed = report(1, 22, 9.0);
    failed.outcome = Err(RunError {
        last_completed_tick: 1,
        failure: RunFailure::MissingAck,
    });
    let reports = [report(0, 11, 1.0), failed, report(2, 33, 4.0)];
    let missing = [CaseManifest {
        index: 3,
        seed: 44,
        duration_ns: 200_000_000,
    }];
    let summary = summarize_trials(&reports, &missing).unwrap();
    assert_eq!(summary.trial_count, 4);
    assert_eq!(summary.success_count, 2);
    assert_eq!(summary.failed_count, 1);
    assert_eq!(summary.missing_count, 1);
    assert!(summary.by_reason_and_seed.iter().any(|row| {
        row.reason == OutcomeReason::MissingAck && row.seed == 22 && row.count == 1
    }));
    assert!(summary
        .by_reason_and_seed
        .iter()
        .any(|row| { row.reason == OutcomeReason::Missing && row.seed == 44 && row.count == 1 }));
    let north = summary
        .metrics
        .iter()
        .find(|metric| metric.field == MetricField::PositionNed(0))
        .unwrap();
    assert_eq!(north.sample_count, 2);
    assert_eq!(north.denominator, 4);
    assert_eq!(
        north.min,
        Some(LinkedExtremum {
            value: 1.0,
            index: 0,
            seed: 11,
        })
    );
    assert_eq!(
        north.max,
        Some(LinkedExtremum {
            value: 4.0,
            index: 2,
            seed: 33,
        })
    );
}

#[test]
fn integer_extrema_above_f64_precision_link_the_exact_case() {
    let high = (1_u64 << 53) + 1;
    let low = 1_u64 << 53;
    let mut reports = [report(0, 11, 1.0), report(1, 22, 1.0)];
    for (report, integer) in reports.iter_mut().zip([high, low]) {
        let state = report.outcome.as_mut().unwrap();
        state.tick = integer;
        state.time_ns = integer;
    }
    let summary = summarize_trials(&reports, &[]).unwrap();

    for field in [MetricField::Tick, MetricField::TimeNs] {
        let metric = summary
            .metrics
            .iter()
            .find(|metric| metric.field == field)
            .unwrap();
        let value = low as f64;
        assert_eq!(
            metric.min,
            Some(LinkedExtremum {
                value,
                index: 1,
                seed: 22,
            }),
            "{field:?}"
        );
        assert_eq!(
            metric.max,
            Some(LinkedExtremum {
                value,
                index: 0,
                seed: 11,
            }),
            "{field:?}"
        );
    }
}

#[test]
fn each_metric_is_built_from_its_own_field_and_axis() {
    const LIMIT: u64 = 1 << 53;
    let mut reports = [report(0, 11, 1.0), report(1, 22, 1.0)];
    let states = [
        (LIMIT + 1, LIMIT, [1.0, 20.0, 3.0], [40.0, 5.0, 60.0]),
        (LIMIT, LIMIT + 1, [10.0, 2.0, 30.0], [4.0, 50.0, 6.0]),
    ];
    for (report, (tick, time_ns, position_ned, velocity_body)) in reports.iter_mut().zip(states) {
        *report.outcome.as_mut().unwrap() = CaseState {
            tick,
            time_ns,
            position_ned,
            velocity_body,
        };
    }
    let summary = summarize_trials(&reports, &[]).unwrap();

    let limit = LIMIT as f64;
    for (field, min, max) in [
        (MetricField::Tick, (limit, 1), (limit, 0)),
        (MetricField::TimeNs, (limit, 0), (limit, 1)),
        (MetricField::PositionNed(0), (1.0, 0), (10.0, 1)),
        (MetricField::PositionNed(1), (2.0, 1), (20.0, 0)),
        (MetricField::PositionNed(2), (3.0, 0), (30.0, 1)),
        (MetricField::VelocityBody(0), (4.0, 1), (40.0, 0)),
        (MetricField::VelocityBody(1), (5.0, 0), (50.0, 1)),
        (MetricField::VelocityBody(2), (6.0, 1), (60.0, 0)),
    ] {
        let metric = summary
            .metrics
            .iter()
            .find(|metric| metric.field == field)
            .unwrap();
        let linked = |(value, index): (f64, u64)| LinkedExtremum {
            value,
            index,
            seed: [11, 22][index as usize],
        };
        assert_eq!(metric.min, Some(linked(min)), "{field:?}");
        assert_eq!(metric.max, Some(linked(max)), "{field:?}");
    }
}

#[test]
fn integer_metric_values_come_from_their_own_field() {
    let mut reports = [report(0, 11, 1.0), report(1, 22, 1.0)];
    for (report, (tick, time_ns)) in reports.iter_mut().zip([(3, 400), (4, 300)]) {
        let state = report.outcome.as_mut().unwrap();
        state.tick = tick;
        state.time_ns = time_ns;
    }
    let summary = summarize_trials(&reports, &[]).unwrap();

    for (field, min, max) in [
        (MetricField::Tick, (3.0, 0, 11), (4.0, 1, 22)),
        (MetricField::TimeNs, (300.0, 1, 22), (400.0, 0, 11)),
    ] {
        let metric = summary
            .metrics
            .iter()
            .find(|metric| metric.field == field)
            .unwrap();
        let linked = |(value, index, seed)| LinkedExtremum { value, index, seed };
        assert_eq!(metric.min, Some(linked(min)), "{field:?}");
        assert_eq!(metric.max, Some(linked(max)), "{field:?}");
    }
}

#[test]
fn repeated_and_overlapping_case_indices_are_refused() {
    let missing = |index, seed| CaseManifest {
        index,
        seed,
        duration_ns: 200_000_000,
    };

    assert_eq!(
        summarize_trials(&[report(3, 11, 1.0), report(3, 22, 2.0)], &[]),
        Err(SummarizeError::DuplicateIndex { index: 3 })
    );
    assert_eq!(
        summarize_trials(&[report(0, 11, 1.0)], &[missing(4, 44), missing(4, 55)]),
        Err(SummarizeError::DuplicateIndex { index: 4 })
    );
    assert_eq!(
        summarize_trials(&[report(0, 11, 1.0), report(1, 22, 2.0)], &[missing(1, 22)]),
        Err(SummarizeError::Overlap { index: 1 })
    );
}

#[test]
fn a_metric_that_is_not_finite_is_refused() {
    assert_eq!(
        summarize_trials(&[report(0, 11, 1.0), report(1, 22, f64::NAN)], &[]),
        Err(SummarizeError::NonFiniteMetric { index: 1 })
    );

    let mut reports = [report(0, 11, 1.0), report(1, 22, 2.0)];
    reports[0].outcome.as_mut().unwrap().velocity_body[2] = f64::INFINITY;
    assert_eq!(
        summarize_trials(&reports, &[]),
        Err(SummarizeError::NonFiniteMetric { index: 0 })
    );
}
