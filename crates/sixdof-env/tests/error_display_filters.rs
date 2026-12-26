//! Filter, airflow and shear errors have their own messages and box as errors.

use std::error::Error;

use sixdof_env::{AirflowError, GustError, LagError, WindShearError};

/// Walk the variants through `next` and check each boxed message.
fn check<E: Error + Copy + 'static>(first: E, next: fn(E) -> Option<E>) {
    let mut seen: Vec<String> = Vec::new();
    for variant in std::iter::successors(Some(first), |&v| next(v)) {
        let boxed: Box<dyn Error> = Box::new(variant);
        let message = boxed.to_string();
        assert!(!message.is_empty(), "{variant:?}");
        assert_ne!(message, format!("{variant:?}"));
        assert!(!seen.contains(&message), "shared message: {message}");
        seen.push(message);
    }
}

#[test]
fn gust_error_messages_are_distinct() {
    check(GustError::InvalidTimeStep, |v| match v {
        GustError::InvalidTimeStep => Some(GustError::InvalidParameters),
        GustError::InvalidParameters => Some(GustError::NonFiniteOutput),
        GustError::NonFiniteOutput => None,
    });
}

#[test]
fn lag_error_messages_are_distinct() {
    check(LagError::InvalidTimeConstant, |v| match v {
        LagError::InvalidTimeConstant => Some(LagError::InvalidLimits),
        LagError::InvalidLimits => Some(LagError::InvalidInitialPosition),
        LagError::InvalidInitialPosition => Some(LagError::NonFiniteCommand),
        LagError::NonFiniteCommand => None,
    });
}

#[test]
fn airflow_error_messages_are_distinct() {
    check(AirflowError::NonFiniteVelocity, |v| match v {
        AirflowError::NonFiniteVelocity => Some(AirflowError::InvalidDensity),
        AirflowError::InvalidDensity => Some(AirflowError::InvalidSoundSpeed),
        AirflowError::InvalidSoundSpeed => Some(AirflowError::UnrepresentableOutput),
        AirflowError::UnrepresentableOutput => None,
    });
}

#[test]
fn wind_shear_error_messages_are_distinct() {
    check(WindShearError::NonFiniteInput, |v| match v {
        WindShearError::NonFiniteInput => Some(WindShearError::InvalidHeightBounds),
        WindShearError::InvalidHeightBounds => None,
    });
}
