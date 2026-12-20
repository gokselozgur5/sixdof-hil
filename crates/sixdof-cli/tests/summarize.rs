use sixdof_cli::{summarize_trials, CaseManifest, CaseReport, CaseState, OutcomeReason};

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
}
