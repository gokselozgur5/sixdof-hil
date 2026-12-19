use sixdof_sensors::{AxisCalibration, IdealImuSample, ImuCalibration, ImuCalibrationError};

const IDEAL: IdealImuSample = IdealImuSample {
    angular_rate_b: [2.0, -3.0, 4.0],
    specific_force_b: [-5.0, 6.0, 7.0],
};

#[test]
fn scales_each_axis_independently() {
    let calibration = ImuCalibration {
        gyro: AxisCalibration {
            matrix: [[2.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, 0.5]],
            ..AxisCalibration::IDENTITY
        },
        accelerometer: AxisCalibration {
            matrix: [[-2.0, 0.0, 0.0], [0.0, 0.5, 0.0], [0.0, 0.0, 3.0]],
            ..AxisCalibration::IDENTITY
        },
    };
    let measured = calibration.apply(IDEAL).unwrap();
    assert_eq!(measured.angular_rate_b, [4.0, 3.0, 2.0]);
    assert_eq!(measured.specific_force_b, [10.0, 3.0, 21.0]);
}

#[test]
fn mixes_axes_and_adds_offsets_in_output_units() {
    let calibration = ImuCalibration {
        gyro: AxisCalibration {
            matrix: [[1.0, 2.0, 0.0], [0.0, 1.0, -1.0], [3.0, 0.0, 1.0]],
            offset: [1.0, 2.0, 3.0],
        },
        accelerometer: AxisCalibration {
            matrix: [[1.0, 0.0, 2.0], [-1.0, 1.0, 0.0], [0.0, -2.0, 1.0]],
            offset: [-1.0, -2.0, -3.0],
        },
    };
    let measured = calibration.apply(IDEAL).unwrap();
    assert_eq!(measured.angular_rate_b, [-3.0, -5.0, 13.0]);
    assert_eq!(measured.specific_force_b, [8.0, 9.0, -8.0]);
}

#[test]
fn identity_preserves_the_ideal_sample() {
    assert_eq!(ImuCalibration::IDENTITY.apply(IDEAL), Ok(IDEAL));
}

#[test]
fn rejects_nonfinite_readings_from_either_sensor() {
    for sample in [
        IdealImuSample {
            angular_rate_b: [0.0, f64::NAN, 0.0],
            ..IDEAL
        },
        IdealImuSample {
            specific_force_b: [0.0, 0.0, f64::NEG_INFINITY],
            ..IDEAL
        },
    ] {
        assert_eq!(
            ImuCalibration::IDENTITY.apply(sample),
            Err(ImuCalibrationError::NonFiniteInput)
        );
    }
}

#[test]
fn rejects_nonfinite_matrix_entries_and_offsets() {
    let mut calibration = ImuCalibration::IDENTITY;
    calibration.gyro.matrix[1][2] = f64::NAN;
    assert_eq!(
        calibration.apply(IDEAL),
        Err(ImuCalibrationError::NonFiniteCoefficient)
    );

    let mut calibration = ImuCalibration::IDENTITY;
    calibration.accelerometer.offset[2] = f64::INFINITY;
    assert_eq!(
        calibration.apply(IDEAL),
        Err(ImuCalibrationError::NonFiniteCoefficient)
    );
}

#[test]
fn rejects_overflow_with_finite_coefficients_and_inputs() {
    let mut calibration = ImuCalibration::IDENTITY;
    calibration.gyro.matrix[0][0] = f64::MAX;
    assert_eq!(
        calibration.apply(IDEAL),
        Err(ImuCalibrationError::NonFiniteOutput)
    );
}
