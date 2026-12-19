use sixdof_sensors::magnetic_reading;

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
