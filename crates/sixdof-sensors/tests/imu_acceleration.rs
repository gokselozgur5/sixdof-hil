use sixdof_dynamics::{RigidBody6Dof, SimClock, SimError};
use sixdof_sensors::{IdealImuSample, ImuSensor, SensorModel};
use std::num::NonZeroU64;

const DT: u64 = 1_000_000;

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
    let g = [0.0, 0.0, 9.8];
    ImuSensor::new(period, DT, clock_at(0), [0.0; 3], g, 31, 33, n, n, n, n).unwrap()
}

fn sample_at(imu: &mut ImuSensor, tick: u64) -> IdealImuSample {
    let state = RigidBody6Dof {
        pos_ned: [0.0; 3],
        vel_b: [0.0; 3],
        quat_nb: [1.0, 0.0, 0.0, 0.0],
        omega_b: [0.0; 3],
    };
    imu.sample(clock_at(tick), &state, &mut ())
        .unwrap()
        .unwrap()
}

#[test]
fn specific_force_follows_the_latest_acceleration() {
    let mut imu = sensor(0.0);
    assert_eq!(sample_at(&mut imu, 1).specific_force_b, [0.0, 0.0, -9.8]);
    imu.set_acceleration([0.0, 0.0, 9.8]).unwrap();
    assert_eq!(sample_at(&mut imu, 2).specific_force_b, [0.0; 3]);
    imu.set_acceleration([1.0, 0.0, 0.0]).unwrap();
    assert_eq!(sample_at(&mut imu, 3).specific_force_b, [1.0, 0.0, -9.8]);
}

#[test]
fn setting_the_same_value_keeps_the_noise_streams() {
    let mut untouched = sensor(0.1);
    let mut imu = sensor(0.1);
    for tick in 1..=2 {
        imu.set_acceleration([0.0; 3]).unwrap();
        assert_eq!(sample_at(&mut imu, tick), sample_at(&mut untouched, tick));
    }
}

#[test]
fn non_finite_acceleration_is_rejected_without_side_effects() {
    let untouched = sample_at(&mut sensor(0.1), 1);
    for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        for axis in 0..3 {
            let mut acceleration = [1.0; 3];
            acceleration[axis] = bad;
            let mut imu = sensor(0.1);
            assert_eq!(
                imu.set_acceleration(acceleration),
                Err(SimError::NonFiniteState)
            );
            assert_eq!(sample_at(&mut imu, 1), untouched);
        }
    }
}
