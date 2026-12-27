use sixdof_dynamics::{RigidBody6Dof, SimClock};
use sixdof_sensors::{IdealImuSample, ImuCalibration, ImuSensor, SensorModel};
use std::num::NonZeroU64;

const DT: u64 = 1_000_000;
const ROTATION: [[f64; 3]; 3] = [[0.0, 1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, 1.0]];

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
