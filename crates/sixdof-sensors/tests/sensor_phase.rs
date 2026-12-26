//! Independent sample phases through the sensor wrappers. Times are in ms.

use sixdof_dynamics::{RigidBody6Dof, SimClock, SimError};
use sixdof_sensors::{BaroSensor, ImuSensor, MagSensor, PvtSensor, SensorModel};
use std::num::NonZeroU64;

const MS: u64 = 1_000_000;
const TICKS: u64 = 1_000;

/// A tick ending at `t` emits if a deadline `first + k * period` lies in
/// `(t - tick, t]` and is later than the start time.
fn reference(period: u64, tick: u64, first: u64, start: u64) -> Vec<u64> {
    let ends = (1..=TICKS).map(|n| start + n * tick);
    ends.filter(|&t| {
        (0..=t / period)
            .map(|k| first + k * period)
            .any(|d| d + tick > t && d <= t && d > start)
    })
    .collect()
}

#[test]
fn reference_matches_the_listed_rows() {
    assert_eq!(reference(4, 1, 4, 0)[..3], [4, 8, 12]);
    assert_eq!(reference(4, 1, 6, 0)[..3], [6, 10, 14]);
    assert_eq!(reference(4, 1, 4, 4)[..3], [8, 12, 16]);
    assert_eq!(reference(10, 3, 10, 0)[..4], [12, 21, 30, 42]);
    assert_eq!(reference(10, 3, 14, 0)[..4], [15, 24, 36, 45]);
    assert_eq!(reference(4, 1, 4, 10)[..3], [12, 16, 20]);
}

fn ns(period: u64) -> NonZeroU64 {
    NonZeroU64::new(period * MS).unwrap()
}

fn clock(tick: u64, ms: u64, dt: u64) -> SimClock {
    SimClock {
        tick,
        time_ns: ms * MS,
        dt_ns: dt * MS,
    }
}

fn state() -> RigidBody6Dof {
    RigidBody6Dof {
        pos_ned: [0.0, 0.0, -100.0],
        vel_b: [0.0; 3],
        quat_nb: [1.0, 0.0, 0.0, 0.0],
        omega_b: [0.0; 3],
    }
}

fn run<S: SensorModel<()>>(mut sensor: S, tick: u64, start: u64) -> Vec<u64> {
    let mut times = Vec::new();
    for n in 1..=TICKS {
        let ms = start + n * tick;
        let sample = sensor.sample(clock(n, ms, tick), &state(), &mut ());
        if sample.unwrap().is_some() {
            times.push(ms);
        }
    }
    times
}

fn pvt(period: u64, first: u64, start: SimClock) -> PvtSensor {
    PvtSensor::new(ns(period), first * MS, start)
}

fn baro(period: u64, first: u64, start: SimClock) -> BaroSensor {
    BaroSensor::new(ns(period), first * MS, start)
}

fn mag(period: u64, first: u64, start: SimClock) -> MagSensor {
    let iron = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    let field = [2.0, 3.0, 5.0];
    MagSensor::new(ns(period), first * MS, start, field, iron, [0.0; 3])
}

fn imu(period: u64, first: u64, start: SimClock) -> ImuSensor {
    let (rest, gravity, zero) = ([0.0; 3], [0.0, 0.0, 9.81], [0.0; 3]);
    ImuSensor::new(
        ns(period),
        first * MS,
        start,
        rest,
        gravity,
        1,
        2,
        zero,
        zero,
        zero,
        zero,
    )
    .unwrap()
}

fn assert_row(period: u64, tick: u64, first: u64, start: u64) {
    let origin = clock(0, start, tick);
    let expected = reference(period, tick, first, start);
    let wrappers = [
        run(pvt(period, first, origin), tick, start),
        run(baro(period, first, origin), tick, start),
        run(mag(period, first, origin), tick, start),
        run(imu(period, first, origin), tick, start),
    ];
    for (wrapper, times) in wrappers.into_iter().enumerate() {
        assert_eq!(times, expected, "wrapper {wrapper}, first {first}");
    }
}

#[test]
fn equal_periods_keep_independent_phases() {
    assert_row(4, 1, 4, 0);
    assert_row(4, 1, 6, 0);
}

#[test]
fn deadline_at_the_start_time_is_excluded() {
    assert_row(4, 1, 4, 4);
}

#[test]
fn deadlines_before_the_start_time_are_skipped_and_keep_the_phase() {
    assert_row(4, 1, 4, 10);
}

#[test]
fn ticks_between_deadlines_emit_on_the_first_tick_after() {
    assert_row(10, 3, 10, 0);
    assert_row(10, 3, 14, 0);
}

fn first_error<S: SensorModel<()>>(mut sensor: S) -> Option<SimError> {
    sensor.sample(clock(1, 10, 10), &state(), &mut ()).err()
}

#[test]
fn two_deadlines_in_one_call_are_out_of_order() {
    let origin = clock(0, 0, 10);
    let errors = [
        first_error(pvt(4, 4, origin)),
        first_error(baro(4, 4, origin)),
        first_error(mag(4, 4, origin)),
        first_error(imu(4, 4, origin)),
    ];
    assert_eq!(errors, [Some(SimError::OutOfOrderTick); 4]);
}

fn errors_from<S: SensorModel<()>>(mut sensor: S) -> [Option<SimError>; 5] {
    [(1, 10), (1, 10), (2, 11), (3, 16), (4, 1000)]
        .map(|(n, ms)| sensor.sample(clock(n, ms, 1), &state(), &mut ()).err())
}

#[test]
fn an_oversized_step_leaves_every_later_call_out_of_order() {
    let origin = clock(0, 0, 1);
    let wrappers = [
        errors_from(pvt(4, 4, origin)),
        errors_from(baro(4, 4, origin)),
        errors_from(mag(4, 4, origin)),
        errors_from(imu(4, 4, origin)),
    ];
    assert_eq!(wrappers, [[Some(SimError::OutOfOrderTick); 5]; 4]);
}
