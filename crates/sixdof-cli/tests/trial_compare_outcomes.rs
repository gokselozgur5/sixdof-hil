use sixdof_cli::{
    compare_trials, CaseManifest, CaseReport, CaseState, OutcomeChange, RunError, RunFailure,
};

const OK: Result<CaseState, RunError> = Ok(CaseState {
    tick: 2,
    time_ns: 2_200_000_000,
    position_ned: [0.0, 0.0, 1.0],
    velocity_body: [0.5, 0.0, 0.0],
});

fn fail(last_completed_tick: u64, failure: RunFailure) -> Result<CaseState, RunError> {
    Err(RunError {
        last_completed_tick,
        failure,
    })
}

fn report(index: u64, seed: u64, outcome: Result<CaseState, RunError>) -> CaseReport {
    CaseReport {
        manifest: CaseManifest {
            index,
            seed,
            duration_ns: 200_000_000,
        },
        outcome,
    }
}

#[test]
fn outcome_changes_record_both_sides_and_skip_equal_outcomes() {
    let lost = fail(1, RunFailure::MissingAck);
    let later = fail(2, RunFailure::MissingAck);
    let unexpected = fail(1, RunFailure::UnexpectedAck { received: 9 });
    let rows = [
        (0, 11, lost, OK),
        (1, 22, OK, lost),
        (2, 33, lost, later),
        (3, 44, lost, unexpected),
        (4, 55, lost, lost),
        (5, 66, OK, OK),
    ];
    let baseline = rows.map(|(index, seed, before, _)| report(index, seed, before));
    let mut candidate = rows.map(|(index, seed, _, after)| report(index, seed, after));
    candidate.reverse();
    let expected =
        [rows[0], rows[1], rows[2], rows[3]].map(|(index, _, baseline, candidate)| OutcomeChange {
            index,
            baseline,
            candidate,
        });
    let comparison = compare_trials(&baseline, &candidate).unwrap();
    assert_eq!(comparison.outcome_changes, expected);
    assert!(comparison.metric_deltas.is_empty());
    assert!(comparison.omitted.is_empty());
    assert!(comparison.seed_mismatches.is_empty());
}
