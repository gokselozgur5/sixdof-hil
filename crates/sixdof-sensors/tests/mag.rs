use sixdof_dynamics::SimError;
use sixdof_sensors::{magnetic_reading, MagnetometerError};

const FIELD: [f64; 3] = [2.0, 3.0, 5.0];
const IDENTITY: [[f64; 3]; 3] = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
const ZERO_OFFSET: [f64; 3] = [0.0; 3];

fn assert_field(actual: [f64; 3], expected: [f64; 3]) {
    for (axis, (actual, expected)) in actual.into_iter().zip(expected).enumerate() {
        assert!(
            (actual - expected).abs() < 1e-12,
            "axis {axis}: expected {expected}, got {actual}"
        );
    }
}

#[test]
fn rotates_before_applying_body_axis_distortion() {
    let soft_iron = [[2.0, 1.0, -1.0], [-1.0, 3.0, 2.0], [1.0, -2.0, 4.0]];
    let hard_iron = [7.0, -11.0, 13.0];
    let cases = [
        // Facing east, forward is east and right is south.
        (
            [1.0, 0.0, 0.0, 1.0],
            [3.0, -2.0, 5.0],
            [-1.0, 1.0, 27.0],
            [6.0, -10.0, 40.0],
        ),
        // Nose straight up, forward is up and body down is north.
        (
            [1.0, 0.0, 1.0, 0.0],
            [-5.0, 3.0, 2.0],
            [-9.0, 18.0, -3.0],
            [-2.0, 7.0, 10.0],
        ),
    ];
    for (attitude, body, scaled, distorted) in cases {
        assert_field(
            magnetic_reading(attitude, FIELD, IDENTITY, ZERO_OFFSET).unwrap(),
            body,
        );
        assert_field(
            magnetic_reading(attitude, FIELD, soft_iron, ZERO_OFFSET).unwrap(),
            scaled,
        );
        assert_field(
            magnetic_reading(attitude, FIELD, soft_iron, hard_iron).unwrap(),
            distorted,
        );
    }
}

const LEVEL: [f64; 4] = [1.0, 0.0, 0.0, 0.0];

#[test]
fn rejects_invalid_attitudes_and_reference_fields() {
    use MagnetometerError::Rotation;

    for (attitude, field, error) in [
        ([0.0; 4], FIELD, SimError::QuaternionDegenerate),
        ([f64::NAN, 0.0, 0.0, 0.0], FIELD, SimError::NonFiniteState),
        (LEVEL, [0.0, f64::INFINITY, 0.0], SimError::NonFiniteState),
    ] {
        assert_eq!(
            magnetic_reading(attitude, field, IDENTITY, ZERO_OFFSET),
            Err(Rotation(error))
        );
    }
}

#[test]
fn rejects_nonfinite_calibration() {
    let mut soft_iron = IDENTITY;
    soft_iron[2][1] = f64::NAN;
    for (matrix, offset) in [
        (soft_iron, ZERO_OFFSET),
        (IDENTITY, [0.0, 0.0, f64::INFINITY]),
    ] {
        assert_eq!(
            magnetic_reading(LEVEL, FIELD, matrix, offset),
            Err(MagnetometerError::NonFiniteCalibration)
        );
    }
}

#[test]
fn rejects_scaling_and_offset_overflow() {
    let mut soft_iron = IDENTITY;
    soft_iron[0][0] = 2.0;
    let field = [f64::MAX, 0.0, 0.0];
    for (matrix, offset) in [(soft_iron, ZERO_OFFSET), (IDENTITY, field)] {
        assert_eq!(
            magnetic_reading(LEVEL, field, matrix, offset),
            Err(MagnetometerError::NonFiniteReading)
        );
    }
}

#[test]
fn hard_iron_alone_offsets_the_rotated_field_in_body_axes() {
    let east_heading = [1.0, 0.0, 0.0, 1.0];
    let offset = [7.0, -11.0, 13.0];
    assert_field(
        magnetic_reading(east_heading, FIELD, IDENTITY, offset).unwrap(),
        [10.0, -13.0, 18.0],
    );
}
