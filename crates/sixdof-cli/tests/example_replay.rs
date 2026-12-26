#![forbid(unsafe_code)]

// Compile the example into the test so both exercise one code path.
#[allow(dead_code)]
#[path = "../examples/example_replay.rs"]
mod example;

use sixdof_cli::{LocalTranscript, ReplayFailure};

#[test]
fn two_runs_agree_and_reach_the_expected_tick() {
    let first = example::replay(&example::record().unwrap()).unwrap();
    let second = example::replay(&example::record().unwrap()).unwrap();
    assert_eq!(first, second);
    assert_eq!(first.final_tick, 8);
}

#[test]
fn recording_without_its_last_record_is_a_typed_error() {
    let complete = example::record().unwrap();
    let mut incomplete = LocalTranscript::new();
    for decision in &complete.records()[..complete.records().len() - 1] {
        incomplete.push(decision.clone());
    }
    let error = example::replay(&incomplete).unwrap_err();
    assert_eq!(error.last_completed_tick, 7);
    assert!(matches!(
        error.failure,
        ReplayFailure::MissingRecord { tick: 7, .. }
    ));
}
