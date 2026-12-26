use std::error::Error;

use sixdof_cli::{AdapterError, AdapterFailure, CheckpointError};
use sixdof_dynamics::SimError;

fn assert_distinct(messages: &[String]) {
    for (index, message) in messages.iter().enumerate() {
        assert!(!message.is_empty());
        assert!(!messages[..index].contains(message), "repeated: {message}");
    }
}

fn assert_sim_source(error: &dyn Error) {
    let source = error.source().and_then(|source| source.downcast_ref());
    assert_eq!(source, Some(&SimError::NonFiniteState));
}

#[test]
fn checkpoint_errors_have_distinct_messages_and_a_source() {
    let revision = |expected, found| CheckpointError::IncompatibleModelRevision { expected, found };
    let dynamics = CheckpointError::Dynamics(SimError::NonFiniteState);
    assert_distinct(&[
        CheckpointError::NotAtSensorBoundary.to_string(),
        revision(1, 2).to_string(),
        revision(2, 1).to_string(),
        dynamics.to_string(),
    ]);
    let message = revision(1, 2).to_string();
    assert!(message.contains('1') && message.contains('2'));
    assert_sim_source(&dynamics);
}

fn adapter_error(failure: AdapterFailure) -> AdapterError {
    AdapterError {
        last_completed_tick: 7,
        failure,
    }
}

#[test]
fn adapter_failures_have_distinct_messages_and_a_source() {
    use AdapterFailure::{ClockMismatch, FutureAck};
    let dynamics = AdapterFailure::Dynamics(SimError::NonFiniteState);
    let (expected, received) = (3, 5);
    let failures = [
        AdapterFailure::Closed,
        AdapterFailure::Timeout,
        ClockMismatch { expected, received },
        ClockMismatch {
            expected: received,
            received: expected,
        },
        FutureAck { expected, received },
        AdapterFailure::CommandPending,
        AdapterFailure::NoPendingCommand,
        AdapterFailure::TickOverflow,
        dynamics,
    ];
    assert_distinct(&failures.map(|failure| failure.to_string()));
    assert_distinct(&failures.map(|failure| adapter_error(failure).to_string()));
    assert_sim_source(&dynamics);
    assert_sim_source(&adapter_error(dynamics));
    assert!(AdapterFailure::Closed.source().is_none());
}

#[test]
fn adapter_error_prefixes_the_last_completed_tick() {
    let failure = AdapterFailure::Timeout;
    assert_eq!(
        adapter_error(failure).to_string(),
        format!("last completed tick 7: {failure}")
    );
}
