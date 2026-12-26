use sixdof_sensors::{imu_at_offset, IdealImuSample};

const R: [f64; 3] = [0.5, 0.0, 0.0];

fn central(angular_rate_b: [f64; 3]) -> IdealImuSample {
    IdealImuSample {
        angular_rate_b,
        specific_force_b: [0.0, 0.0, -9.81],
    }
}

#[test]
fn circular_motion_adds_centripetal_force() {
    let sample = imu_at_offset(central([0.0, 0.0, 2.0]), [0.0; 3], R).unwrap();
    assert_eq!(sample.angular_rate_b, [0.0, 0.0, 2.0]);
    assert_eq!(sample.specific_force_b, [-2.0, 0.0, -9.81]);
}

#[test]
fn angular_acceleration_is_crossed_with_offset() {
    let sample = imu_at_offset(central([0.0; 3]), [0.0, 0.0, 3.0], R).unwrap();
    assert_eq!(sample.angular_rate_b, [0.0; 3]);
    assert_eq!(sample.specific_force_b, [0.0, 1.5, -9.81]);
}
