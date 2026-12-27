use sixdof_sensors::{imu_in_mount_frame, IdealImuSample, MountError};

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

#[test]
fn nonrigid_transform_is_rejected_and_the_truth_sample_is_kept() {
    let stretch = [[2.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    // Orthogonal with determinant -1, so orthogonality alone would accept it.
    let reflection = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, -1.0]];
    let truth = SAMPLE;
    for matrix in [stretch, reflection, [[0.0; 3]; 3], [[f64::MAX; 3]; 3]] {
        let result = imu_in_mount_frame(truth, matrix);
        assert_eq!(result, Err(MountError::NotRigid), "{matrix:?}");
    }
    assert_eq!(truth, SAMPLE);
}

#[test]
fn non_finite_inputs_are_rejected() {
    for value in [f64::NAN, f64::INFINITY] {
        let mut matrix = IDENTITY;
        matrix[1][2] = value;
        let result = imu_in_mount_frame(SAMPLE, matrix);
        assert_eq!(result, Err(MountError::NonFinite));
        let mut sample = SAMPLE;
        sample.angular_rate_b[2] = value;
        let result = imu_in_mount_frame(sample, IDENTITY);
        assert_eq!(result, Err(MountError::NonFinite));
    }
}

#[test]
fn errors_describe_the_rejection() {
    let error: &dyn std::error::Error = &MountError::NotRigid;
    assert_eq!(
        error.to_string(),
        "mounting transform must be a proper rotation"
    );
    assert_eq!(
        MountError::NonFinite.to_string(),
        "mounting transform and IMU readings must be finite"
    );
}

#[test]
fn rotation_mixing_all_axes_sums_every_term_of_a_row() {
    let (one, two) = (1.0 / 3.0, 2.0 / 3.0);
    let matrix = [[two, -one, two], [two, two, -one], [-one, two, two]];
    let input = IdealImuSample {
        angular_rate_b: [1.0, 2.0, 3.0],
        specific_force_b: [3.0, 6.0, -9.0],
    };
    let mounted = imu_in_mount_frame(input, matrix).unwrap();
    let actual = [mounted.angular_rate_b, mounted.specific_force_b];
    let expected = [[2.0, 1.0, 3.0], [-6.0, 9.0, -3.0]];
    for (a, e) in actual.iter().flatten().zip(expected.iter().flatten()) {
        assert!((a - e).abs() <= 1e-12, "{actual:?}");
    }
}

#[test]
fn rotation_check_tolerates_rounding_but_not_a_larger_error() {
    let mut matrix = IDENTITY;
    matrix[0][0] = 1.0 + 1e-12;
    assert!(imu_in_mount_frame(SAMPLE, matrix).is_ok());
    matrix[0][0] = 1.0 + 1e-8;
    let result = imu_in_mount_frame(SAMPLE, matrix);
    assert_eq!(result, Err(MountError::NotRigid));
}
