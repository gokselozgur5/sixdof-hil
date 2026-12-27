use sixdof_dynamics::{RigidBody6Dof, SimClock, SimError};
use sixdof_sensors::{IdealImuSample, ImuCalibration, ImuSensor, MountError, SensorModel};
use std::num::NonZeroU64;

const DT: u64 = 1_000_000;
const ROTATION: [[f64; 3]; 3] = [[0.0, 1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, 1.0]];
const OBLIQUE: [[f64; 3]; 3] = [[0.6, 0.8, 0.0], [-0.8, 0.6, 0.0], [0.0, 0.0, 1.0]];

fn clock_at(tick: u64) -> SimClock {
    SimClock {
        tick,
        time_ns: tick * DT,
        dt_ns: DT,
    }
}

fn sensor(noise: f64) -> ImuSensor {
    let n = [noise; 3];
    let period = NonZeroU64::new(DT).unwrap();
    let gravity = [0.0, 0.0, 9.8];
    ImuSensor::new(
        period,
        DT,
        clock_at(0),
        [0.0; 3],
        gravity,
        31,
        33,
        n,
        n,
        n,
        n,
    )
    .unwrap()
}

fn sample(imu: &mut ImuSensor, tick: u64, omega_b: [f64; 3]) -> IdealImuSample {
    let state = RigidBody6Dof {
        pos_ned: [0.0; 3],
        vel_b: [0.0; 3],
        quat_nb: [1.0, 0.0, 0.0, 0.0],
        omega_b,
    };
    let due = imu.sample(clock_at(tick), &state, &mut ()).unwrap();
    due.unwrap()
}

#[test]
fn rotation_expresses_the_sample_in_sensor_axes() {
    let mut imu = sensor(0.0);
    imu.set_mounting_rotation(ROTATION).unwrap();
    let got = sample(&mut imu, 1, [1.0, 2.0, 3.0]);
    assert_eq!(got.angular_rate_b, [2.0, -1.0, 3.0]);
    assert_eq!(got.specific_force_b, [0.0, 0.0, -9.8]);
}

#[test]
fn rotation_is_applied_before_calibration() {
    let mut imu = sensor(0.0);
    let mut calibration = ImuCalibration::IDENTITY;
    calibration.gyro.offset = [0.25, 0.0, 0.0];
    imu.set_calibration(calibration).unwrap();
    imu.set_mounting_rotation(ROTATION).unwrap();
    let got = sample(&mut imu, 1, [1.0, 2.0, 3.0]);
    assert_eq!(got.angular_rate_b, [2.25, -1.0, 3.0]);
}

#[test]
fn lever_arm_is_applied_before_rotation() {
    let mut imu = sensor(0.0);
    imu.set_mounting_offset([0.5, 0.0, 0.0], [0.0; 3]).unwrap();
    imu.set_mounting_rotation(ROTATION).unwrap();
    let got = sample(&mut imu, 1, [0.0, 0.0, 2.0]);
    assert_eq!(got.specific_force_b, [0.0, 2.0, -9.8]);
}

fn bits(sample: IdealImuSample) -> [[u64; 3]; 2] {
    [sample.angular_rate_b, sample.specific_force_b].map(|v| v.map(f64::to_bits))
}

#[test]
fn identity_rotation_leaves_the_default_output_bit_identical() {
    let identity = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    let mut untouched = sensor(0.1);
    let mut imu = sensor(0.1);
    imu.set_mounting_rotation(identity).unwrap();
    for tick in [1, 2] {
        let expected = sample(&mut untouched, tick, [1.0, 2.0, 3.0]);
        let got = sample(&mut imu, tick, [1.0, 2.0, 3.0]);
        assert_eq!(bits(got), bits(expected));
    }
}

#[test]
fn rejected_rotation_leaves_the_sensor_unchanged() {
    let stretched = [[2.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    let mut imu = sensor(0.1);
    let rejected = imu.set_mounting_rotation(stretched);
    assert_eq!(rejected, Err(MountError::NotRigid));
    let expected = sample(&mut sensor(0.1), 1, [1.0, 2.0, 3.0]);
    assert_eq!(sample(&mut imu, 1, [1.0, 2.0, 3.0]), expected);
}

#[test]
fn rejected_rotation_keeps_the_rotation_in_effect() {
    let reflection = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, -1.0]];
    let mut not_finite = ROTATION;
    not_finite[1][2] = f64::NAN;
    let mut imu = sensor(0.0);
    imu.set_mounting_rotation(ROTATION).unwrap();
    let rejected = imu.set_mounting_rotation(reflection);
    assert_eq!(rejected, Err(MountError::NotRigid));
    let rejected = imu.set_mounting_rotation(not_finite);
    assert_eq!(rejected, Err(MountError::NonFinite));
    let got = sample(&mut imu, 1, [1.0, 2.0, 3.0]);
    assert_eq!(got.angular_rate_b, [2.0, -1.0, 3.0]);
}

#[test]
fn overflowing_rotation_fails_and_leaves_the_sensor_unchanged() {
    let mut imu = sensor(0.1);
    let mut control = sensor(0.1);
    imu.set_mounting_rotation(OBLIQUE).unwrap();
    control.set_mounting_rotation(OBLIQUE).unwrap();
    let state = RigidBody6Dof {
        pos_ned: [0.0; 3],
        vel_b: [0.0; 3],
        quat_nb: [1.0, 0.0, 0.0, 0.0],
        omega_b: [1.5e308, 1.5e308, 0.0],
    };
    let failed = imu.sample(clock_at(1), &state, &mut ());
    assert_eq!(failed, Err(SimError::NonFiniteState));
    let expected = sample(&mut control, 1, [1.0, 2.0, 3.0]);
    assert_eq!(sample(&mut imu, 1, [1.0, 2.0, 3.0]), expected);
}
