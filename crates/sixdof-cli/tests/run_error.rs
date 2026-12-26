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

#[test]
fn serialized_report_format_is_pinned() {
    let cases = [
        (
            RunFailure::Dynamics(SimError::NonFiniteState),
            r#"{"last_completed_tick":7,"kind":"dynamics","detail":"NonFiniteState"}"#,
        ),
        (
            RunFailure::UnexpectedAck { received: 9 },
            r#"{"last_completed_tick":7,"kind":"unexpected_ack","received":9}"#,
        ),
        (
            RunFailure::MissingAck,
            r#"{"last_completed_tick":7,"kind":"missing_ack"}"#,
        ),
        (
            RunFailure::ClockOverflow,
            r#"{"last_completed_tick":7,"kind":"clock_overflow"}"#,
        ),
    ];

    for (failure, expected) in cases {
        assert_eq!(serde_json::to_string(&error(failure)).unwrap(), expected);
    }
}
