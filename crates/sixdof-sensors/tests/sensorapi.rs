use sixdof_dynamics::{RigidBody6Dof, SimClock, SimError};
use sixdof_sensors::{
    ideal_imu, ideal_pvt, magnetic_reading, simulated_pressure, BaroSensor, IdealImuSample,
    ImuSensor, MagSensor, PvtSensor, SensorModel,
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

#[test]
fn imu_only_emits_on_the_first_millisecond() {
    let mut q = Quartet::new();
    let clock = clock_at(1);
    let mut rng = 0u64;
    assert!(q.imu.sample(clock, &STATE, &mut rng).unwrap().is_some());
    assert_eq!(q.mag.sample(clock, &STATE, &mut rng).unwrap(), None);
    assert_eq!(q.baro.sample(clock, &STATE, &mut rng).unwrap(), None);
    assert_eq!(q.pvt.sample(clock, &STATE, &mut rng).unwrap(), None);
}

#[test]
fn mag_emits_without_baro_at_ten_milliseconds() {
    let mut q = Quartet::new();
    let mut rng = 0u64;
    for tick in 1..=10 {
        let clock = clock_at(tick);
        let _ = q.imu.sample(clock, &STATE, &mut rng).unwrap();
        let mag = q.mag.sample(clock, &STATE, &mut rng).unwrap();
        let baro = q.baro.sample(clock, &STATE, &mut rng).unwrap();
        let pvt = q.pvt.sample(clock, &STATE, &mut rng).unwrap();
        if tick < 10 {
            assert_eq!(mag, None, "mag at {tick}");
        } else {
            let expected =
                magnetic_reading(STATE.quat_nb, FIELD_NED, IDENTITY_IRON, ZERO_HARD_IRON).unwrap();
            assert_eq!(
                mag,
                Some(expected),
                "mag first failing time {}",
                clock.time_ns
            );
            assert_eq!(baro, None);
            assert_eq!(pvt, None);
        }
    }
}

#[derive(Debug, PartialEq)]
struct Replay {
    imu_t: Vec<u64>,
    mag_t: Vec<u64>,
    baro_t: Vec<u64>,
    pvt_t: Vec<u64>,
    imu_s: Vec<IdealImuSample>,
}

fn replay() -> Replay {
    let mut q = Quartet::new();
    let mut imu_t = Vec::new();
    let mut mag_t = Vec::new();
    let mut baro_t = Vec::new();
    let mut pvt_t = Vec::new();
    let mut imu_s = Vec::new();
    let pressure = simulated_pressure(100.0).unwrap();
    let field = magnetic_reading(STATE.quat_nb, FIELD_NED, IDENTITY_IRON, ZERO_HARD_IRON).unwrap();
    let pvt = ideal_pvt(&STATE).unwrap();
    for tick in 1..=TICKS {
        let clock = clock_at(tick);
        let mut rng = 0u64;
        if let Some(sample) = q.imu.sample(clock, &STATE, &mut rng).unwrap() {
            imu_t.push(clock.time_ns);
            imu_s.push(sample);
        }
        if let Some(sample) = q.mag.sample(clock, &STATE, &mut rng).unwrap() {
            assert_eq!(sample, field, "mag first failing time {}", clock.time_ns);
            mag_t.push(clock.time_ns);
        }
        if let Some(sample) = q.baro.sample(clock, &STATE, &mut rng).unwrap() {
            assert_eq!(
                sample, pressure,
                "baro first failing time {}",
                clock.time_ns
            );
            baro_t.push(clock.time_ns);
        }
        if let Some(sample) = q.pvt.sample(clock, &STATE, &mut rng).unwrap() {
            assert_eq!(sample, pvt, "pvt first failing time {}", clock.time_ns);
            pvt_t.push(clock.time_ns);
        }
    }
    Replay {
        imu_t,
        mag_t,
        baro_t,
        pvt_t,
        imu_s,
    }
}

#[test]
fn identical_streams_replay_mixed_rate_output_times() {
    let first = replay();
    let second = replay();
    assert_eq!(first.imu_t, expected_times(DT, DT), "imu times");
    assert_eq!(first.mag_t, expected_times(10 * DT, 10 * DT), "mag times");
    assert_eq!(first.baro_t, expected_times(20 * DT, 20 * DT), "baro times");
    assert_eq!(first.pvt_t, expected_times(100 * DT, 100 * DT), "pvt times");
    assert_eq!(first.imu_t.len(), 200);
    assert_eq!(first.mag_t.len(), 20);
    assert_eq!(first.baro_t.len(), 10);
    assert_eq!(first.pvt_t.len(), 2);
    assert_eq!(first, second);
    let ideal = ideal_imu(&STATE, ACCEL_NED, GRAVITY_NED).unwrap();
    assert_ne!(first.imu_s[0], ideal, "imu noise must be enabled");
}

fn drive(q: &mut Quartet, tick: u64, state: &RigidBody6Dof) {
    let clock = clock_at(tick);
    let mut rng = 0u64;
    q.imu.sample(clock, state, &mut rng).unwrap();
    q.mag.sample(clock, state, &mut rng).unwrap();
    q.baro.sample(clock, state, &mut rng).unwrap();
    q.pvt.sample(clock, state, &mut rng).unwrap();
}

fn assert_same_tick(trial: &mut Quartet, control: &mut Quartet, tick: u64) {
    let clock = clock_at(tick);
    let mut rng = 0u64;
    let t = clock.time_ns;
    assert_eq!(
        trial.imu.sample(clock, &STATE, &mut rng).unwrap(),
        control.imu.sample(clock, &STATE, &mut rng).unwrap(),
        "imu {t}"
    );
    assert_eq!(
        trial.mag.sample(clock, &STATE, &mut rng).unwrap(),
        control.mag.sample(clock, &STATE, &mut rng).unwrap(),
        "mag {t}"
    );
    assert_eq!(
        trial.baro.sample(clock, &STATE, &mut rng).unwrap(),
        control.baro.sample(clock, &STATE, &mut rng).unwrap(),
        "baro {t}"
    );
    assert_eq!(
        trial.pvt.sample(clock, &STATE, &mut rng).unwrap(),
        control.pvt.sample(clock, &STATE, &mut rng).unwrap(),
        "pvt {t}"
    );
}

#[test]
fn invalid_imu_quaternion_leaves_other_streams_unchanged() {
    let mut control = Quartet::new();
    let mut trial = Quartet::new();
    for tick in 1..=4 {
        drive(&mut control, tick, &STATE);
        drive(&mut trial, tick, &STATE);
    }
    let mut bad = STATE;
    bad.quat_nb = [0.0; 4];
    let clock = clock_at(5);
    let mut rng = 0u64;
    assert_eq!(
        trial.imu.sample(clock, &bad, &mut rng),
        Err(SimError::QuaternionDegenerate)
    );
    let control_imu = control.imu.sample(clock, &STATE, &mut rng).unwrap();
    assert_eq!(
        trial.imu.sample(clock, &STATE, &mut rng).unwrap(),
        control_imu
    );
    drive(&mut control, 5, &STATE);
    trial.mag.sample(clock, &STATE, &mut rng).unwrap();
    trial.baro.sample(clock, &STATE, &mut rng).unwrap();
    trial.pvt.sample(clock, &STATE, &mut rng).unwrap();
    for tick in 6..=20 {
        assert_same_tick(&mut trial, &mut control, tick);
    }
}

#[test]
fn invalid_baro_altitude_leaves_other_streams_unchanged() {
    let mut control = Quartet::new();
    let mut trial = Quartet::new();
    for tick in 1..=19 {
        drive(&mut control, tick, &STATE);
        drive(&mut trial, tick, &STATE);
    }
    let mut bad = STATE;
    bad.pos_ned[2] = 1.0;
    let clock = clock_at(20);
    let mut rng = 0u64;
    assert_eq!(
        trial.baro.sample(clock, &bad, &mut rng),
        Err(SimError::NonFiniteState)
    );
    let control_baro = control.baro.sample(clock, &STATE, &mut rng).unwrap();
    assert_eq!(
        trial.baro.sample(clock, &STATE, &mut rng).unwrap(),
        control_baro
    );
    drive(&mut control, 20, &STATE);
    trial.imu.sample(clock, &STATE, &mut rng).unwrap();
    trial.mag.sample(clock, &STATE, &mut rng).unwrap();
    trial.pvt.sample(clock, &STATE, &mut rng).unwrap();
    for tick in 21..=40 {
        assert_same_tick(&mut trial, &mut control, tick);
    }
}

#[test]
fn invalid_mag_and_pvt_leave_other_streams_unchanged() {
    let mut control = Quartet::new();
    let mut trial = Quartet::new();
    for tick in 1..=9 {
        drive(&mut control, tick, &STATE);
        drive(&mut trial, tick, &STATE);
    }
    let clock = clock_at(10);
    let mut rng = 0u64;
    let mut bad_mag = STATE;
    bad_mag.quat_nb = [0.0; 4];
    assert_eq!(
        trial.mag.sample(clock, &bad_mag, &mut rng),
        Err(SimError::QuaternionDegenerate)
    );
    let control_mag = control.mag.sample(clock, &STATE, &mut rng).unwrap();
    assert_eq!(
        trial.mag.sample(clock, &STATE, &mut rng).unwrap(),
        control_mag
    );
    drive(&mut control, 10, &STATE);
    trial.imu.sample(clock, &STATE, &mut rng).unwrap();
    trial.baro.sample(clock, &STATE, &mut rng).unwrap();
    trial.pvt.sample(clock, &STATE, &mut rng).unwrap();
    for tick in 11..=99 {
        drive(&mut control, tick, &STATE);
        drive(&mut trial, tick, &STATE);
    }
    let clock = clock_at(100);
    let mut bad_pvt = STATE;
    bad_pvt.pos_ned[0] = f64::NAN;
    assert_eq!(
        trial.pvt.sample(clock, &bad_pvt, &mut rng),
        Err(SimError::NonFiniteState)
    );
    let control_pvt = control.pvt.sample(clock, &STATE, &mut rng).unwrap();
    assert_eq!(
        trial.pvt.sample(clock, &STATE, &mut rng).unwrap(),
        control_pvt
    );
    drive(&mut control, 100, &STATE);
    trial.imu.sample(clock, &STATE, &mut rng).unwrap();
    trial.mag.sample(clock, &STATE, &mut rng).unwrap();
    trial.baro.sample(clock, &STATE, &mut rng).unwrap();
    assert_same_tick(&mut trial, &mut control, 101);
}

#[test]
fn clock_guards_and_nonfinite_imu_leave_streams_unchanged() {
    let mut control = Quartet::new();
    let mut trial = Quartet::new();
    drive(&mut control, 1, &STATE);
    drive(&mut trial, 1, &STATE);
    let clock = clock_at(1);
    let mut rng = 0u64;
    assert_eq!(trial.imu.sample(clock, &STATE, &mut rng).unwrap(), None);
    let mut zero_dt = clock_at(2);
    zero_dt.dt_ns = 0;
    assert_eq!(
        trial.imu.sample(zero_dt, &STATE, &mut rng),
        Err(SimError::InvalidStepSize)
    );
    let mut back = clock_at(2);
    back.time_ns = 0;
    assert_eq!(
        trial.baro.sample(back, &STATE, &mut rng),
        Err(SimError::OutOfOrderTick)
    );
    let mut nan_omega = STATE;
    nan_omega.omega_b[1] = f64::NAN;
    assert_eq!(
        trial.imu.sample(clock_at(2), &nan_omega, &mut rng),
        Err(SimError::NonFiniteState)
    );
    let mut zero_quat = STATE;
    zero_quat.quat_nb = [0.0; 4];
    assert!(trial.baro.sample(clock_at(2), &zero_quat, &mut rng).is_ok());
    drive(&mut control, 2, &STATE);
    trial.imu.sample(clock_at(2), &STATE, &mut rng).unwrap();
    trial.mag.sample(clock_at(2), &STATE, &mut rng).unwrap();
    trial.pvt.sample(clock_at(2), &STATE, &mut rng).unwrap();
    assert_same_tick(&mut trial, &mut control, 3);
}

#[test]
fn two_imu_deadlines_in_one_sample_are_out_of_order() {
    let mut q = Quartet::new();
    let mut rng = 0u64;
    assert_eq!(
        q.imu.sample(clock_at(3), &STATE, &mut rng),
        Err(SimError::OutOfOrderTick)
    );
    assert!(q
        .imu
        .sample(clock_at(1), &STATE, &mut rng)
        .unwrap()
        .is_some());
}
