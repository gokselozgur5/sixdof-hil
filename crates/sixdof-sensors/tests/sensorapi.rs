use sixdof_dynamics::{RigidBody6Dof, SimClock, SimError};
use sixdof_sensors::{
    ideal_imu, ideal_pvt, magnetic_reading, simulated_pressure, BaroSensor, ImuSensor, MagSensor,
    PvtSensor, SensorModel,
};
use std::num::NonZeroU64;

const DT: u64 = 1_000_000;
const TICKS: u64 = 200;
const START: SimClock = SimClock {
    tick: 0,
    time_ns: 0,
    dt_ns: DT,
};
const STATE: RigidBody6Dof = RigidBody6Dof {
    pos_ned: [0.0, 0.0, -100.0],
    vel_b: [0.0, 0.0, 0.0],
    quat_nb: [1.0, 0.0, 0.0, 0.0],
    omega_b: [0.0, 0.0, 0.0],
};
const ACCEL_NED: [f64; 3] = [0.0, 0.0, 0.0];
const GRAVITY_NED: [f64; 3] = [0.0, 0.0, 9.81];
const FIELD_NED: [f64; 3] = [2.0, 3.0, 5.0];
const IDENTITY_IRON: [[f64; 3]; 3] = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
const ZERO_HARD_IRON: [f64; 3] = [0.0, 0.0, 0.0];

fn period(ns: u64) -> NonZeroU64 {
    NonZeroU64::new(ns).unwrap()
}

fn clock_at(tick: u64) -> SimClock {
    SimClock {
        tick,
        time_ns: tick * DT,
        dt_ns: DT,
    }
}

fn expected_times(first_ns: u64, period_ns: u64) -> Vec<u64> {
    let mut times = Vec::new();
    let mut time_ns = first_ns;
    while time_ns <= TICKS * DT {
        times.push(time_ns);
        time_ns += period_ns;
    }
    times
}

struct Quartet {
    imu: ImuSensor,
    mag: MagSensor,
    baro: BaroSensor,
    pvt: PvtSensor,
}

impl Quartet {
    fn new() -> Self {
        Self {
            imu: ImuSensor::new(
                period(DT),
                DT,
                START,
                ACCEL_NED,
                GRAVITY_NED,
                31,
                33,
                [0.01, 0.02, 0.03],
                [0.1, 0.2, 0.3],
                [0.01, 0.02, 0.03],
                [0.1, 0.2, 0.3],
            )
            .unwrap(),
            mag: MagSensor::new(
                period(10 * DT),
                10 * DT,
                START,
                FIELD_NED,
                IDENTITY_IRON,
                ZERO_HARD_IRON,
            ),
            baro: BaroSensor::new(period(20 * DT), 20 * DT, START),
            pvt: PvtSensor::new(period(100 * DT), 100 * DT, START),
        }
    }
}
