use sixdof_dynamics::{RigidBody6Dof, SimClock, SimError};
use sixdof_sensors::{IdealImuSample, ImuCalibration, ImuSensor, SensorModel};
use std::num::NonZeroU64;

const DT: u64 = 1_000_000;
const R: [f64; 3] = [0.5, 0.0, 0.0];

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

fn sample(imu: &mut ImuSensor, yaw_rate: f64) -> IdealImuSample {
    let state = RigidBody6Dof {
        pos_ned: [0.0; 3],
        vel_b: [0.0; 3],
        quat_nb: [1.0, 0.0, 0.0, 0.0],
        omega_b: [0.0, 0.0, yaw_rate],
    };
    imu.sample(clock_at(1), &state, &mut ()).unwrap().unwrap()
}

#[test]
fn default_mounting_is_at_the_center_of_mass() {
    let got = sample(&mut sensor(0.0), 2.0);
    assert_eq!(got.specific_force_b, [0.0, 0.0, -9.8]);
}

#[test]
fn offset_adds_centripetal_force() {
    let mut imu = sensor(0.0);
    imu.set_mounting_offset(R, [0.0; 3]).unwrap();
    assert_eq!(sample(&mut imu, 2.0).specific_force_b, [-2.0, 0.0, -9.8]);
}

#[test]
fn offset_is_applied_before_calibration() {
    let mut imu = sensor(0.0);
    let mut calibration = ImuCalibration::IDENTITY;
    calibration.accelerometer.matrix[0][0] = 2.0;
    imu.set_calibration(calibration).unwrap();
    imu.set_mounting_offset(R, [0.0; 3]).unwrap();
    assert_eq!(sample(&mut imu, 2.0).specific_force_b, [-4.0, 0.0, -9.8]);
}

#[test]
fn angular_acceleration_adds_tangential_force() {
    let mut imu = sensor(0.0);
    imu.set_mounting_offset(R, [0.0, 0.0, 3.0]).unwrap();
    assert_eq!(sample(&mut imu, 0.0).specific_force_b, [0.0, 1.5, -9.8]);
}

#[test]
fn non_finite_mounting_is_rejected_without_side_effects() {
    let untouched = sample(&mut sensor(0.1), 2.0);
    for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        let cases = [([bad, 0.0, 0.0], [0.0; 3]), (R, [0.0, 0.0, bad])];
        for (offset, alpha) in cases {
            let mut imu = sensor(0.1);
            assert_eq!(
                imu.set_mounting_offset(offset, alpha),
                Err(SimError::NonFiniteState)
            );
            assert_eq!(sample(&mut imu, 2.0), untouched);
        }
    }
}

#[test]
fn failed_offset_sample_leaves_the_sensor_unchanged() {
    let untouched = sample(&mut sensor(0.1), 2.0);
    let state = RigidBody6Dof {
        pos_ned: [0.0; 3],
        vel_b: [0.0; 3],
        quat_nb: [1.0, 0.0, 0.0, 0.0],
        omega_b: [0.0, 0.0, 2.0],
    };
    let mut imu = sensor(0.1);
    imu.set_mounting_offset([1e308, 0.0, 0.0], [0.0; 3])
        .unwrap();
    assert_eq!(
        imu.sample(clock_at(1), &state, &mut ()),
        Err(SimError::NonFiniteState)
    );
    imu.set_mounting_offset([0.0; 3], [0.0; 3]).unwrap();
    assert_eq!(
        imu.sample(clock_at(1), &state, &mut ()),
        Ok(Some(untouched))
    );
}
