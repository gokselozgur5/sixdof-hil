use sixdof_dynamics::SimError;
use sixdof_vehicles::{TableError, TiltError, TrimReportError};
use std::error::Error;

fn assert_distinct(errors: &[&dyn Error]) {
    let messages: Vec<String> = errors.iter().map(ToString::to_string).collect();
    for (i, message) in messages.iter().enumerate() {
        assert!(!message.is_empty());
        assert!(!messages[..i].contains(message), "repeated: {message}");
    }
}

#[test]
fn table_messages_are_distinct_and_keep_the_knot() {
    use TableError::*;
    assert_distinct(&[
        &InvalidBounds,
        &NonFiniteCoefficient,
        &AngleOutOfRange,
        &InvalidKnot([0, 1]),
        &InvalidKnot([2, 3]),
        &DuplicateKnot([0, 1]),
        &MissingKnot([0, 1]),
    ]);
    let message = InvalidKnot([2, 3]).to_string();
    assert!(message.contains('2') && message.contains('3'), "{message}");
}

#[test]
fn tilt_messages_are_distinct() {
    use TiltError::*;
    assert_distinct(&[&NonFiniteInput, &NegativeThrust, &AngleOutOfRange]);
}

#[test]
fn trim_report_messages_are_distinct_and_expose_the_source() {
    use TrimReportError::*;
    let dynamics = Dynamics(SimError::NonFiniteState);
    assert_distinct(&[&NonFiniteInput, &NonPositiveMass, &dynamics]);
    let source = dynamics.source().and_then(|e| e.downcast_ref::<SimError>());
    assert_eq!(source, Some(&SimError::NonFiniteState));
    let inner = SimError::NonFiniteState.to_string();
    assert!(dynamics.to_string().contains(&inner));
    assert!(NonPositiveMass.source().is_none());
}
