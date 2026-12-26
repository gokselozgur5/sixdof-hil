use sixdof_dynamics::SimError;
use sixdof_vehicles::{GearError, StallError, WingLoadError};
use std::error::Error;
use std::fmt::Debug;

fn assert_messages<E: Error + Debug>(errors: &[E]) {
    let messages: Vec<String> = errors.iter().map(ToString::to_string).collect();
    for (i, (error, message)) in errors.iter().zip(&messages).enumerate() {
        assert!(!message.is_empty());
        assert_ne!(*message, format!("{error:?}"));
        assert!(!messages[..i].contains(message), "repeated: {message}");
    }
}

#[test]
fn gear_messages_are_distinct() {
    use GearError::*;
    assert_messages(&[
        NonFiniteParameter,
        NonPositiveStiffness,
        NegativeDamping,
        DegenerateNormal,
        NonUpwardNormal,
        Dynamics(SimError::NonFiniteState),
    ]);
}

#[test]
fn gear_exposes_only_the_dynamics_source() {
    let boxed: Box<dyn Error> = Box::new(GearError::Dynamics(SimError::NonFiniteState));
    let source = boxed.source().and_then(|e| e.downcast_ref::<SimError>());
    assert_eq!(source, Some(&SimError::NonFiniteState));
    let inner = SimError::NonFiniteState.to_string();
    assert!(boxed.to_string().contains(&inner));
    assert!(GearError::NonPositiveStiffness.source().is_none());
}

#[test]
fn wing_load_messages_are_distinct() {
    use WingLoadError::*;
    assert_messages(&[
        InvalidReference,
        InvalidPressure,
        NonFiniteCoefficient,
        Overflow,
    ]);
}

#[test]
fn stall_messages_are_distinct() {
    use StallError::*;
    assert_messages(&[InvalidInterval, InsufficientAttackCoverage]);
}
