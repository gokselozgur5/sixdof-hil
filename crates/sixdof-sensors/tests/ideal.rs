use sixdof_dynamics::{RigidBody6Dof, SimError};
use sixdof_sensors::ideal_imu;
use std::f64::consts::FRAC_1_SQRT_2;

const GRAVITY: [f64; 3] = [0.0, 0.0, 9.81];

fn stationary(quat_nb: [f64; 4]) -> RigidBody6Dof {
    RigidBody6Dof {
        pos_ned: [0.0; 3],
        vel_b: [0.0; 3],
        quat_nb,
        omega_b: [0.0; 3],
    }
}

fn assert_vector(actual: [f64; 3], expected: [f64; 3]) {
    for (axis, (actual, expected)) in actual.into_iter().zip(expected).enumerate() {
        assert!(
            (actual - expected).abs() <= 1e-12,
            "axis {axis}: expected {expected}, got {actual}"
        );
    }
}

#[test]
fn stationary_level_reads_upward_specific_force() {
    let state = stationary([1.0, 0.0, 0.0, 0.0]);
    let sample = ideal_imu(&state, [0.0; 3], GRAVITY).unwrap();
    assert_eq!(sample.angular_rate_b, [0.0; 3]);
    assert_vector(sample.specific_force_b, [0.0, 0.0, -9.81]);
}

#[test]
fn positive_roll_maps_upward_specific_force_to_negative_body_y() {
    // A positive quarter turn about body X maps body Y to NED down.
    let state = stationary([FRAC_1_SQRT_2, FRAC_1_SQRT_2, 0.0, 0.0]);
    let sample = ideal_imu(&state, [0.0; 3], GRAVITY).unwrap();
    assert_eq!(sample.angular_rate_b, [0.0; 3]);
    assert_vector(sample.specific_force_b, [0.0, -9.81, 0.0]);
}

#[test]
fn gravity_only_free_fall_preserves_body_angular_rate() {
    let mut state = stationary([FRAC_1_SQRT_2, FRAC_1_SQRT_2, 0.0, 0.0]);
    state.omega_b = [0.25, -0.5, 1.5];
    let sample = ideal_imu(&state, GRAVITY, GRAVITY).unwrap();
    assert_eq!(sample.angular_rate_b, [0.25, -0.5, 1.5]);
    assert_vector(sample.specific_force_b, [0.0; 3]);
}

#[test]
fn rejects_invalid_attitudes() {
    for (attitude, error) in [
        ([0.0; 4], SimError::QuaternionDegenerate),
        ([1.0, 0.0, f64::NAN, 0.0], SimError::NonFiniteState),
    ] {
        assert_eq!(
            ideal_imu(&stationary(attitude), [0.0; 3], GRAVITY),
            Err(error)
        );
    }
}

#[test]
fn rejects_non_finite_rates_accelerations_and_force() {
    let mut invalid_rate = stationary([1.0, 0.0, 0.0, 0.0]);
    invalid_rate.omega_b[1] = f64::INFINITY;
    assert_eq!(
        ideal_imu(&invalid_rate, [0.0; 3], GRAVITY),
        Err(SimError::NonFiniteState)
    );

    let state = stationary([1.0, 0.0, 0.0, 0.0]);
    for (acceleration, gravity) in [
        ([f64::NAN, 0.0, 0.0], GRAVITY),
        ([0.0; 3], [0.0, 0.0, f64::INFINITY]),
        ([0.0, 0.0, f64::MAX], [0.0, 0.0, -f64::MAX]),
    ] {
        assert_eq!(
            ideal_imu(&state, acceleration, gravity),
            Err(SimError::NonFiniteState)
        );
    }
}
