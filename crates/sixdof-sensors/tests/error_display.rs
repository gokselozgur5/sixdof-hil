use sixdof_dynamics::SimError;
use sixdof_sensors::{BarometerError, ImuCalibrationError, MagHeadingError, MagnetometerError};
use std::error::Error;

/// Boxes each variant and requires non-empty, pairwise distinct messages.
fn assert_distinct_messages<E: Error + Copy + 'static>(variants: &[E]) {
    let mut seen = Vec::new();
    for &variant in variants {
        let boxed: Box<dyn Error> = Box::new(variant);
        let message = boxed.to_string();
        assert!(!message.is_empty());
        assert!(!seen.contains(&message), "duplicate message: {message}");
        seen.push(message);
    }
}

#[test]
fn barometer_and_calibration_errors_have_distinct_messages() {
    assert_distinct_messages(&[
        BarometerError::InvalidAltitude,
        BarometerError::InvalidPressure,
        BarometerError::InvalidReferencePressure,
        BarometerError::PressureOutOfRange,
    ]);
    assert_distinct_messages(&[
        ImuCalibrationError::NonFiniteCoefficient,
        ImuCalibrationError::NonFiniteInput,
        ImuCalibrationError::NonFiniteOutput,
    ]);
}

#[test]
fn magnetic_errors_have_distinct_messages() {
    assert_distinct_messages(&[
        MagnetometerError::Rotation(SimError::QuaternionDegenerate),
        MagnetometerError::Rotation(SimError::NonFiniteState),
        MagnetometerError::NonFiniteCalibration,
        MagnetometerError::NonFiniteReading,
    ]);
    assert_distinct_messages(&[
        MagHeadingError::NonFiniteInput,
        MagHeadingError::DegenerateGravity,
        MagHeadingError::DegenerateField,
        MagHeadingError::UnobservableHeading,
        MagHeadingError::NonFiniteHeading,
    ]);
}
