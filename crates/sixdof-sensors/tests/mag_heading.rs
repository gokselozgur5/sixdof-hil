use sixdof_dynamics::{hamilton_product, ned_to_body};
use sixdof_sensors::{magnetic_reading, tilt_compensated_heading, MagHeadingError};
use std::f64::consts::PI;

const GRAVITY_NED: [f64; 3] = [0.0, 0.0, 9.81];
const FIELD_NED: [f64; 3] = [2.0, 0.0, 5.0];
const IDENTITY: [[f64; 3]; 3] = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
const ZERO_OFFSET: [f64; 3] = [0.0; 3];

fn quat_rpy(roll: f64, pitch: f64, yaw: f64) -> [f64; 4] {
    let q_roll = [(0.5 * roll).cos(), (0.5 * roll).sin(), 0.0, 0.0];
    let q_pitch = [(0.5 * pitch).cos(), 0.0, (0.5 * pitch).sin(), 0.0];
    let q_yaw = [(0.5 * yaw).cos(), 0.0, 0.0, (0.5 * yaw).sin()];
    hamilton_product(q_yaw, hamilton_product(q_pitch, q_roll).unwrap()).unwrap()
}

fn body_sample(quat: [f64; 4], field_ned: [f64; 3]) -> ([f64; 3], [f64; 3]) {
    let gravity_b = ned_to_body(quat, GRAVITY_NED).unwrap();
    let field_b = magnetic_reading(quat, field_ned, IDENTITY, ZERO_OFFSET).unwrap();
    let rotated = ned_to_body(quat, field_ned).unwrap();
    for (actual, expected) in field_b.into_iter().zip(rotated) {
        assert!((actual - expected).abs() <= 1e-12);
    }
    (field_b, gravity_b)
}

fn wrap_pi(angle: f64) -> f64 {
    (angle + PI).rem_euclid(2.0 * PI) - PI
}

fn assert_heading(actual: f64, expected: f64) {
    let error = wrap_pi(actual - expected).abs();
    assert!(error <= 1e-12, "heading {actual} vs {expected}");
}

fn expected_heading(yaw: f64, field_ned: [f64; 3]) -> f64 {
    wrap_pi(yaw - field_ned[1].atan2(field_ned[0]))
}

#[test]
fn recovers_level_north_heading() {
    let (field_b, gravity_b) = body_sample([1.0, 0.0, 0.0, 0.0], FIELD_NED);
    assert_heading(
        tilt_compensated_heading(field_b, gravity_b).unwrap(),
        expected_heading(0.0, FIELD_NED),
    );
}

#[test]
fn recovers_level_cardinal_headings() {
    let half = std::f64::consts::FRAC_1_SQRT_2;
    for (quat, yaw) in [
        ([half, 0.0, 0.0, half], 0.5 * PI),
        ([half, 0.0, 0.0, -half], -0.5 * PI),
        ([0.0, 0.0, 0.0, 1.0], PI),
    ] {
        let (field_b, gravity_b) = body_sample(quat, FIELD_NED);
        let heading = tilt_compensated_heading(field_b, gravity_b).unwrap();
        assert_heading(heading, expected_heading(yaw, FIELD_NED));
        if yaw == 0.5 * PI {
            assert!(wrap_pi(field_b[1].atan2(field_b[0]) - yaw).abs() > 1.0);
        }
    }
}

#[test]
fn keeps_heading_under_roll_and_pitch() {
    let roll = 30.0_f64.to_radians();
    let pitch = 30.0_f64.to_radians();
    for (quat, untilted_gap) in [
        (quat_rpy(roll, 0.0, 0.0), 0.8),
        (quat_rpy(0.0, pitch, 0.0), 3.0),
    ] {
        let (field_b, gravity_b) = body_sample(quat, FIELD_NED);
        let heading = tilt_compensated_heading(field_b, gravity_b).unwrap();
        assert_heading(heading, expected_heading(0.0, FIELD_NED));
        let untilted = (-field_b[1]).atan2(field_b[0]);
        assert!(wrap_pi(untilted - heading).abs() > untilted_gap);
    }
}

#[test]
fn recovers_heading_on_compound_tilt_poses() {
    let poses = [
        (20.0_f64, -15.0_f64, 40.0_f64.to_radians()),
        (-35.0, 25.0, -70.0_f64.to_radians()),
        (-25.0, 40.0, 0.0),
        (45.0, 60.0, 0.5 * PI),
    ];
    for (roll, pitch, yaw) in poses {
        let quat = quat_rpy(roll.to_radians(), pitch.to_radians(), yaw);
        let (field_b, gravity_b) = body_sample(quat, FIELD_NED);
        let heading = tilt_compensated_heading(field_b, gravity_b).unwrap();
        assert_heading(heading, expected_heading(yaw, FIELD_NED));
    }
}

const FIELD_EAST_NED: [f64; 3] = [2.0, 3.0, 5.0];

#[test]
fn recovers_heading_with_an_east_field_component() {
    let yaw = 40.0_f64.to_radians();
    for (quat, pose_yaw) in [
        ([1.0, 0.0, 0.0, 0.0], 0.0),
        (
            quat_rpy(20.0_f64.to_radians(), -15.0_f64.to_radians(), yaw),
            yaw,
        ),
    ] {
        let (field_b, gravity_b) = body_sample(quat, FIELD_EAST_NED);
        let heading = tilt_compensated_heading(field_b, gravity_b).unwrap();
        assert_heading(heading, expected_heading(pose_yaw, FIELD_EAST_NED));
        assert!(wrap_pi(heading - pose_yaw).abs() > 0.2);
    }
}

#[test]
fn rejects_specific_force_as_gravity_on_a_compound_pose() {
    let yaw = 40.0_f64.to_radians();
    let quat = quat_rpy(20.0_f64.to_radians(), -15.0_f64.to_radians(), yaw);
    let (field_b, gravity_b) = body_sample(quat, FIELD_NED);
    let heading = tilt_compensated_heading(field_b, gravity_b).unwrap();
    assert_heading(heading, expected_heading(yaw, FIELD_NED));
    let flipped = gravity_b.map(|component| -component);
    let wrong = tilt_compensated_heading(field_b, flipped).unwrap();
    assert!(wrap_pi(wrong - heading).abs() > 1.0);
    let scaled = ned_to_body(quat, [0.0, 0.0, 9.80665]).unwrap();
    assert_heading(
        tilt_compensated_heading(field_b, scaled).unwrap(),
        expected_heading(yaw, FIELD_NED),
    );
}

const VERTICAL_NED: [f64; 3] = [0.0, 0.0, 5.0];
const NEAR_VERTICAL_NED: [f64; 3] = [1.0e-8, 0.0, 5.0];
const SHALLOW_NED: [f64; 3] = [0.01, 0.0, 5.0];

#[test]
fn rejects_unobservable_vertical_magnetic_fields() {
    let yaw = 40.0_f64.to_radians();
    let pitched = quat_rpy(0.0, 30.0_f64.to_radians(), yaw);
    for (quat, field_ned) in [
        ([1.0, 0.0, 0.0, 0.0], VERTICAL_NED),
        (pitched, VERTICAL_NED),
        (pitched, NEAR_VERTICAL_NED),
    ] {
        let (field_b, gravity_b) = body_sample(quat, field_ned);
        assert_eq!(
            tilt_compensated_heading(field_b, gravity_b),
            Err(MagHeadingError::UnobservableHeading)
        );
        if field_ned == VERTICAL_NED && quat != [1.0, 0.0, 0.0, 0.0] {
            let body_z_ratio = field_b[2].abs() / 5.0;
            assert!(body_z_ratio > 1e-6);
        }
    }
}

#[test]
fn keeps_a_shallow_magnetic_field_observable() {
    let yaw = 40.0_f64.to_radians();
    let quat = quat_rpy(0.0, 30.0_f64.to_radians(), yaw);
    let (field_b, gravity_b) = body_sample(quat, SHALLOW_NED);
    let heading = tilt_compensated_heading(field_b, gravity_b).unwrap();
    assert_heading(heading, expected_heading(yaw, SHALLOW_NED));
}

#[test]
fn rejects_nonfinite_and_degenerate_heading_inputs() {
    let field = [2.0, 0.0, 5.0];
    let gravity = [0.0, 0.0, 9.81];
    for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        for axis in 0..3 {
            let mut bad_field = field;
            let mut bad_gravity = gravity;
            bad_field[axis] = bad;
            bad_gravity[axis] = bad;
            assert_eq!(
                tilt_compensated_heading(bad_field, gravity),
                Err(MagHeadingError::NonFiniteInput)
            );
            assert_eq!(
                tilt_compensated_heading(field, bad_gravity),
                Err(MagHeadingError::NonFiniteInput)
            );
        }
    }
    assert_eq!(
        tilt_compensated_heading([0.0; 3], gravity),
        Err(MagHeadingError::DegenerateField)
    );
    assert_eq!(
        tilt_compensated_heading(field, [0.0; 3]),
        Err(MagHeadingError::DegenerateGravity)
    );
    assert_eq!(
        tilt_compensated_heading([0.0; 3], [0.0; 3]),
        Err(MagHeadingError::DegenerateGravity)
    );
    assert_eq!(
        tilt_compensated_heading([0.0; 3], [f64::NAN, 0.0, 9.81]),
        Err(MagHeadingError::NonFiniteInput)
    );
    assert_eq!(
        tilt_compensated_heading([f64::NAN, 0.0, 5.0], [0.0; 3]),
        Err(MagHeadingError::NonFiniteInput)
    );
}

#[test]
fn a_heading_straight_south_is_plus_pi() {
    let gravity_b = [0.0, 0.0, 9.80665];
    for east in [0.0, 1e-20] {
        let field_b = [-20000.0, east, 40000.0];
        assert_eq!(tilt_compensated_heading(field_b, gravity_b), Ok(PI));
    }
}
