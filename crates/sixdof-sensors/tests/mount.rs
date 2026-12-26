use sixdof_sensors::{imu_in_mount_frame, IdealImuSample};

const IDENTITY: [[f64; 3]; 3] = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
const SAMPLE: IdealImuSample = IdealImuSample {
    angular_rate_b: [1.0, 2.0, 3.0],
    specific_force_b: [4.0, 5.0, -9.8],
};

#[test]
fn quarter_turn_expresses_both_vectors_in_sensor_axes() {
    let turn = [[0.0, 1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, 1.0]];
    let mounted = imu_in_mount_frame(SAMPLE, turn).unwrap();
    assert_eq!(mounted.angular_rate_b, [2.0, -1.0, 3.0]);
    assert_eq!(mounted.specific_force_b, [5.0, -4.0, -9.8]);
}

#[test]
fn identity_returns_the_input_bit_for_bit() {
    let input = IdealImuSample {
        angular_rate_b: [-0.0, 0.0, -0.0],
        specific_force_b: [0.1, -0.0, -9.8],
    };
    let mounted = imu_in_mount_frame(input, IDENTITY).unwrap();
    let bits = |s: IdealImuSample| {
        (
            s.angular_rate_b.map(f64::to_bits),
            s.specific_force_b.map(f64::to_bits),
        )
    };
    assert_eq!(bits(mounted), bits(input));
}
