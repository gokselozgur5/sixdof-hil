use sixdof_dynamics::ned_to_body;
use sixdof_sensors::{magnetic_reading, tilt_compensated_heading};
use std::f64::consts::PI;

const GRAVITY_NED: [f64; 3] = [0.0, 0.0, 9.81];
const FIELD_NED: [f64; 3] = [2.0, 0.0, 5.0];
const IDENTITY: [[f64; 3]; 3] = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
const ZERO_OFFSET: [f64; 3] = [0.0; 3];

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
