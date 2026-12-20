use sixdof_cli::{
    summarize_trials, CaseManifest, CaseReport, CaseState, LinkedExtremum, MetricField,
    OutcomeReason,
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
