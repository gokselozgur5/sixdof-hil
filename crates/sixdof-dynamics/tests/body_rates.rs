use std::f64::consts::FRAC_PI_2;

use sixdof_dynamics::{relative_angular_displacement, SimError};

#[test]
fn incremental_rotation_crosses_quaternion_sign_boundary() {
    let attitudes = [170.0_f64, 190.0, 210.0].map(|angle| {
        let (sin, cos) = (angle.to_radians() / 2.0).sin_cos();
        [cos.abs(), 0.0, 0.0, sin.copysign(cos)]
    });

    for pair in attitudes.windows(2) {
        let actual = relative_angular_displacement(pair[0], pair[1], 10).unwrap();
        assert_eq!([actual[0], actual[1]], [0.0; 2]);
        assert!((actual[2] - 20.0_f64.to_radians()).abs() < 1e-14);
    }
}

#[test]
fn equivalent_signs_produce_zero_and_zero_interval_is_rejected() {
    let start = [1.0, 2.0, 3.0, 4.0];
    let opposite = start.map(|component| -component);
    assert_eq!(
        relative_angular_displacement(start, opposite, 10),
        Ok([0.0; 3])
    );
    assert_eq!(
        relative_angular_displacement(start, opposite, 0),
        Err(SimError::InvalidStepSize)
    );
}

#[test]
fn displacement_is_expressed_in_previous_body_axes() {
    let start = [1.0, 1.0, 0.0, 0.0];
    let end = [0.5, 0.5, 0.5, 0.5];
    let actual = relative_angular_displacement(start, end, 10).unwrap();
    for (observed, expected) in actual.into_iter().zip([0.0, FRAC_PI_2, 0.0]) {
        assert!((observed - expected).abs() < 1e-14);
    }
}

#[test]
fn half_turn_uses_the_same_axis_for_both_quaternion_signs() {
    let start = [1.0, 0.0, 0.0, 0.0];
    for axis in [-1.0, 1.0] {
        let end = [0.0, 0.0, axis, 0.0];
        let actual = relative_angular_displacement(start, end, 1).unwrap();
        assert_eq!(actual, [0.0, std::f64::consts::PI, 0.0]);
    }
}

#[test]
fn very_small_rotation_preserves_a_nonzero_displacement() {
    let start = [1.0, 0.0, 0.0, 0.0];
    let end = [1.0, 1e-200, 0.0, 0.0];
    let actual = relative_angular_displacement(start, end, 1).unwrap();
    assert_eq!(actual, [2e-200, 0.0, 0.0]);
}

#[test]
fn nonidentity_half_turn_preserves_axis_tie_break() {
    let cases = [
        (
            [1.0, 1.0, 1.0, 2.0],
            [-1.0, -2.0, 1.0, 1.0],
            [0.0, 1.0, 0.0],
        ),
        (
            [1.0, 1.0, 2.0, 3.0],
            [-3.0, 2.0, -1.0, 1.0],
            [0.0, 0.0, 1.0],
        ),
    ];
    for (start, end, axis) in cases {
        for sign in [-1.0, 1.0] {
            let actual = relative_angular_displacement(start, end.map(|x| sign * x), 1).unwrap();
            assert_eq!(actual, axis.map(|x| x * std::f64::consts::PI));
        }
    }
}

#[test]
fn unit_attitudes_preserve_half_turn_axis_tie_break() {
    use sixdof_dynamics::normalize_quaternion;

    let previous_y = normalize_quaternion([1.0, 1.0, 1.0, 2.0]).unwrap();
    let [w, x, y, z] = previous_y;
    let first = relative_angular_displacement(previous_y, [-y, -z, w, x], 1).unwrap();
    assert_eq!(first, [0.0, std::f64::consts::PI, 0.0]);

    let previous_z = normalize_quaternion([1.0, 1.0, 2.0, 3.0]).unwrap();
    let [w, x, y, z] = previous_z;
    let second = relative_angular_displacement(previous_z, [-z, y, -x, w], 1).unwrap();
    assert_eq!(second, [0.0, 0.0, std::f64::consts::PI]);
}

#[test]
fn near_half_turn_keeps_the_shortest_axis() {
    let identity = [1.0, 0.0, 0.0, 0.0];
    let actual =
        relative_angular_displacement(identity, [-f64::EPSILON, 1.0, 0.0, 0.0], 1).unwrap();
    assert!(actual[0] < 0.0);
    assert!(actual[0].abs() < std::f64::consts::PI);
}

#[test]
fn rejects_invalid_attitudes_on_either_side() {
    let valid = [1.0, 0.0, 0.0, 0.0];
    for (invalid, error) in [
        ([0.0; 4], SimError::QuaternionDegenerate),
        ([1.0, f64::NAN, 0.0, 0.0], SimError::NonFiniteState),
    ] {
        assert_eq!(relative_angular_displacement(valid, invalid, 1), Err(error));
        assert_eq!(relative_angular_displacement(invalid, valid, 1), Err(error));
    }
}
