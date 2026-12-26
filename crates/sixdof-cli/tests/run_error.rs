use std::error::Error;

use sixdof_cli::{RunError, RunFailure};
use sixdof_dynamics::SimError;

fn error(failure: RunFailure) -> RunError {
    RunError {
        last_completed_tick: 7,
        failure,
    }
}

#[test]
fn dynamics_forwards_display_and_source() {
    let inner = SimError::NonFiniteState;
    let error = error(RunFailure::Dynamics(inner));

    assert_eq!(
        error.to_string(),
        format!("last completed tick 7: dynamics transition failed: {inner}")
    );
    assert_eq!(
        error.source().and_then(|e| e.downcast_ref::<SimError>()),
        Some(&inner)
    );
}

#[test]
fn missing_ack_has_no_source() {
    assert!(error(RunFailure::MissingAck).source().is_none());
}
