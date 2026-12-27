use sixdof_dynamics::{RigidBody6Dof, SimClock, SimError};
use sixdof_sensors::{
    AxisQuantizer, IdealImuSample, ImuCalibration, ImuCalibrationError, ImuSensor, QuantizeError,
    SensorModel,
};
use std::num::NonZeroU64;

const START: SimClock = SimClock {
    tick: 0,
    time_ns: 0,
    dt_ns: 100,
};
const GYRO: AxisQuantizer = AxisQuantizer {
    scale: [0.5; 3],
    limit: [2; 3],
};

fn sensor(noise: f64) -> ImuSensor {
    let (period, n) = (NonZeroU64::new(100).unwrap(), [noise; 3]);
    ImuSensor::new(
        period,
        100,
        START,
        [0.0; 3],
        [0.0, 0.0, 9.8],
        31,
        33,
        n,
        n,
        n,
        n,
    )
    .unwrap()
}

fn first_sample(imu: &mut ImuSensor) -> IdealImuSample {
    try_sample(imu, [0.25, -0.25, 1.3]).unwrap().unwrap()
}

fn try_sample(imu: &mut ImuSensor, omega_b: [f64; 3]) -> Result<Option<IdealImuSample>, SimError> {
    let state = RigidBody6Dof {
        pos_ned: [0.0; 3],
        vel_b: [0.0; 3],
        quat_nb: [1.0, 0.0, 0.0, 0.0],
        omega_b,
    };
    let mut clock = START;
    clock.advance().unwrap();
    imu.sample(clock, &state, &mut ())
}

#[test]
fn default_sensor_reports_the_ideal_rate() {
    let sample = first_sample(&mut sensor(0.0));
    assert_eq!(sample.angular_rate_b, [0.25, -0.25, 1.3]);
}

#[test]
fn calibrates_before_quantizing_and_leaves_accel_unclipped() {
    for offset in [0.0, 0.25] {
        let mut imu = sensor(0.0);
        let mut calibration = ImuCalibration::IDENTITY;
        calibration.gyro.offset[0] = offset;
        imu.set_calibration(calibration).unwrap();
        imu.set_quantizers(Some(GYRO), None).unwrap();
        let sample = first_sample(&mut imu);
        assert_eq!(sample.angular_rate_b, [0.5, -0.5, 1.0]);
        assert_eq!(sample.specific_force_b, [0.0, 0.0, -9.8]);
        assert_eq!(imu.saturated(), [[false, false, true], [false; 3]]);
    }
}

#[test]
fn rejected_scale_leaves_the_sensor_untouched() {
    for scale in [0.0, f64::NAN] {
        let (mut imu, mut untouched) = (sensor(0.1), sensor(0.1));
        let bad = AxisQuantizer {
            scale: [scale; 3],
            ..GYRO
        };
        let result = imu.set_quantizers(Some(GYRO), Some(bad));
        assert_eq!(result, Err(QuantizeError::InvalidScale));
        assert_eq!(first_sample(&mut imu), first_sample(&mut untouched));
    }
}

#[test]
fn quantizes_accel_and_leaves_the_rate_unclipped() {
    let mut imu = sensor(0.0);
    let accel = AxisQuantizer {
        limit: [4; 3],
        ..GYRO
    };
    imu.set_quantizers(None, Some(accel)).unwrap();
    let sample = first_sample(&mut imu);
    assert_eq!(sample.specific_force_b, [0.0, 0.0, -2.0]);
    assert_eq!(sample.angular_rate_b, [0.25, -0.25, 1.3]);
    assert_eq!(imu.saturated(), [[false; 3], [false, false, true]]);
}

#[test]
fn failed_sample_restores_the_noise_state() {
    let huge = [1.7e308; 3];
    let expected = first_sample(&mut sensor(0.1));

    let mut imu = sensor(0.1);
    let overflow = AxisQuantizer {
        scale: [1e308; 3],
        limit: [9; 3],
    };
    imu.set_quantizers(Some(overflow), None).unwrap();
    assert_eq!(try_sample(&mut imu, huge), Err(SimError::NonFiniteState));
    imu.set_quantizers(None, None).unwrap();
    assert_eq!(first_sample(&mut imu), expected);

    let mut imu = sensor(0.1);
    let mut calibration = ImuCalibration::IDENTITY;
    calibration.gyro.offset[0] = 1.7e308;
    imu.set_calibration(calibration).unwrap();
    assert_eq!(try_sample(&mut imu, huge), Err(SimError::NonFiniteState));
    imu.set_calibration(ImuCalibration::IDENTITY).unwrap();
    assert_eq!(first_sample(&mut imu), expected);
}

#[test]
fn rejected_calibration_leaves_the_sensor_untouched() {
    let (mut imu, mut untouched) = (sensor(0.1), sensor(0.1));
    let mut bad = ImuCalibration::IDENTITY;
    bad.gyro.offset[0] = f64::NAN;
    let result = imu.set_calibration(bad);
    assert_eq!(result, Err(ImuCalibrationError::NonFiniteCoefficient));
    assert_eq!(first_sample(&mut imu), first_sample(&mut untouched));
}

#[test]
fn calls_without_a_sample_keep_the_saturation_flags() {
    let mut imu = sensor(0.0);
    imu.set_quantizers(Some(GYRO), None).unwrap();
    first_sample(&mut imu);
    let clipped = [[false, false, true], [false; 3]];
    assert_eq!(imu.saturated(), clipped);

    assert_eq!(try_sample(&mut imu, [0.0; 3]), Ok(None));
    assert_eq!(imu.saturated(), clipped);

    let state = RigidBody6Dof {
        pos_ned: [0.0; 3],
        vel_b: [0.0; 3],
        quat_nb: [1.0, 0.0, 0.0, 0.0],
        omega_b: [f64::NAN, 0.0, 0.0],
    };
    let mut clock = START;
    clock.advance().unwrap();
    clock.advance().unwrap();
    let result = imu.sample(clock, &state, &mut ());
    assert_eq!(result, Err(SimError::NonFiniteState));
    assert_eq!(imu.saturated(), clipped);
}

#[test]
fn late_exits_without_a_sample_keep_the_saturation_flags() {
    let clipped = [[false, false, true], [false; 3]];
    let state = RigidBody6Dof {
        pos_ned: [0.0; 3],
        vel_b: [0.0; 3],
        quat_nb: [1.0, 0.0, 0.0, 0.0],
        omega_b: [1.7e308; 3],
    };
    let mut second = START;
    second.advance().unwrap();
    second.advance().unwrap();

    // Period of two ticks: the second tick is accepted but not due.
    let (period, n) = (NonZeroU64::new(200).unwrap(), [0.0; 3]);
    let gravity = [0.0, 0.0, 9.8];
    let mut slow = ImuSensor::new(period, 100, START, n, gravity, 31, 33, n, n, n, n).unwrap();
    slow.set_quantizers(Some(GYRO), None).unwrap();
    first_sample(&mut slow);
    assert_eq!(slow.sample(second, &state, &mut ()), Ok(None));
    assert_eq!(slow.saturated(), clipped);

    // Due at the second tick, but the quantized rate overflows.
    let mut imu = sensor(0.0);
    imu.set_quantizers(Some(GYRO), None).unwrap();
    first_sample(&mut imu);
    let overflow = AxisQuantizer {
        scale: [1e308; 3],
        limit: [9; 3],
    };
    imu.set_quantizers(Some(overflow), None).unwrap();
    let result = imu.sample(second, &state, &mut ());
    assert_eq!(result, Err(SimError::NonFiniteState));
    assert_eq!(imu.saturated(), clipped);
}
