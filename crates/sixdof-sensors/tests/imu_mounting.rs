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
