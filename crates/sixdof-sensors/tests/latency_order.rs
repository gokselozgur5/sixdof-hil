use sixdof_dynamics::{RigidBody6Dof, SimClock};
use sixdof_sensors::{ideal_pvt, LatencyOrderQueue};

fn clock(time_ns: u64) -> SimClock {
    SimClock {
        tick: time_ns,
        time_ns,
        dt_ns: 1,
    }
}

fn sample() -> sixdof_sensors::PvtSample {
    ideal_pvt(&RigidBody6Dof {
        pos_ned: [10.0, 20.0, -30.0],
        vel_b: [1.0, 2.0, 3.0],
        quat_nb: [0.0, 0.0, 0.0, 1.0],
        omega_b: [0.0; 3],
    })
    .unwrap()
}

#[test]
fn compares_delivery_stamps_for_nonuniform_latency() {
    let mut queue = LatencyOrderQueue::<3>::new();
    let sample = sample();
    queue.push(clock(10), sample, 15).unwrap();
    queue.push(clock(20), sample, 2).unwrap();
    queue.push(clock(30), sample, 10).unwrap();

    assert_eq!(queue.pop_ready(clock(21)), None);
    let first = queue.pop_ready(clock(22)).unwrap();
    let second = queue.pop_ready(clock(25)).unwrap();
    let third = queue.pop_ready(clock(40)).unwrap();

    assert_eq!(
        [
            (first.measurement_ns, first.deadline_ns, first.delivery_ns),
            (
                second.measurement_ns,
                second.deadline_ns,
                second.delivery_ns
            ),
            (third.measurement_ns, third.deadline_ns, third.delivery_ns),
        ],
        [(20, 22, 22), (10, 25, 25), (30, 40, 40)]
    );
    assert_eq!(queue.pop_ready(clock(40)), None);
}

#[test]
fn resolves_tied_delivery_without_rewriting_source_timestamps() {
    let mut queue = LatencyOrderQueue::<2>::new();
    let sample = sample();
    queue.push(clock(10), sample, 10).unwrap();
    queue.push(clock(15), sample, 5).unwrap();

    let first = queue.pop_ready(clock(20)).unwrap();
    let second = queue.pop_ready(clock(20)).unwrap();
    assert_eq!(first.measurement_ns, 10);
    assert_eq!(second.measurement_ns, 15);
    assert_eq!(first.deadline_ns, 20);
    assert_eq!(second.deadline_ns, 20);
    assert_eq!(first.delivery_ns, 20);
    assert_eq!(second.delivery_ns, 20);
    assert_eq!(queue.pop_ready(clock(20)), None);
}
