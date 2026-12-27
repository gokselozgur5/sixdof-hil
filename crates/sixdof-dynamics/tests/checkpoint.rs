use sixdof_dynamics::{MassProperties, RigidBody6Dof, SimClock, SimError, Snapshot, Wrench};

const BODY: RigidBody6Dof = RigidBody6Dof {
    pos_ned: [1.0, -2.0, -30.0],
    vel_b: [12.0, 0.5, -0.25],
    quat_nb: [1.0, 0.0, 0.0, 0.0],
    omega_b: [0.3, -0.2, 0.1],
};

fn clock(tick: u64, time_ns: u64, dt_ns: u64) -> SimClock {
    SimClock {
        tick,
        time_ns,
        dt_ns,
    }
}

#[test]
fn accepts_only_consistent_clocks() {
    let good = clock(3, 3_000_000, 1_000_000);
    let restored = Snapshot::new(BODY, good).unwrap().restore();
    assert_eq!(restored, (BODY, good));
    for (bad, error) in [
        (clock(3, 2_000_000, 1_000_000), SimError::OutOfOrderTick),
        (clock(u64::MAX, u64::MAX - 1, 2), SimError::OutOfOrderTick),
        (clock(0, 0, 0), SimError::InvalidStepSize),
    ] {
        assert_eq!(Snapshot::new(BODY, bad), Err(error));
    }
}

fn step(body: &mut RigidBody6Dof, clock: &mut SimClock) {
    let inertia = [[2.0, 0.0, 0.0], [0.0, 3.0, 0.0], [0.0, 0.0, 4.0]];
    let mass = MassProperties::new(2.0, inertia).unwrap();
    let wrench = Wrench {
        force_b: [4.0, -1.0, 2.0],
        torque_b: [0.5, -0.25, 0.75],
    };
    body.step(clock, &mass, wrench, [0.0, 0.0, 9.81]).unwrap();
}

fn bits(body: RigidBody6Dof) -> Vec<u64> {
    let values = body.pos_ned.into_iter().chain(body.vel_b);
    let values = values.chain(body.quat_nb).chain(body.omega_b);
    values.map(f64::to_bits).collect()
}

#[test]
fn resumed_trace_matches_from_every_split_tick() {
    for split in 0..=10 {
        let (mut body, mut time) = (BODY, clock(0, 0, 10_000_000));
        for _ in 0..split {
            step(&mut body, &mut time);
        }
        let (mut resumed, mut resumed_time) = Snapshot::new(body, time).unwrap().restore();
        for _ in split..10 {
            step(&mut body, &mut time);
            step(&mut resumed, &mut resumed_time);
            assert_eq!(bits(resumed), bits(body), "split {split}");
            assert_eq!(resumed_time, time, "split {split}");
        }
    }
}

#[test]
fn rejects_non_finite_body_values() {
    for value in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        let mut bodies = [BODY; 4];
        bodies[0].pos_ned[2] = value;
        bodies[1].vel_b[0] = value;
        bodies[2].quat_nb[3] = value;
        bodies[3].omega_b[1] = value;
        for body in bodies {
            let saved = Snapshot::new(body, clock(0, 0, 1));
            assert_eq!(saved, Err(SimError::NonFiniteState));
        }
    }
}

#[test]
fn accepts_clocks_with_a_nonzero_start_time() {
    for good in [
        clock(0, 1, 1),
        clock(0, 2_000_000_000, 100_000_000),
        clock(3, 2_300_000_000, 100_000_000),
    ] {
        let restored = Snapshot::new(BODY, good).map(Snapshot::restore);
        assert_eq!(restored, Ok((BODY, good)));
    }
    let early = Snapshot::new(BODY, clock(2, 1, 1));
    assert_eq!(early, Err(SimError::OutOfOrderTick));
}

#[test]
fn resumed_trace_matches_from_an_offset_start() {
    let (mut body, mut time) = (BODY, clock(0, 2_000_000_000, 10_000_000));
    for _ in 0..2 {
        step(&mut body, &mut time);
    }
    let (mut resumed, mut resumed_time) = Snapshot::new(body, time).unwrap().restore();
    for _ in 2..4 {
        step(&mut body, &mut time);
        step(&mut resumed, &mut resumed_time);
    }
    assert_eq!(bits(resumed), bits(body));
    assert_eq!(resumed_time, time);
    assert_eq!(time, clock(4, 2_040_000_000, 10_000_000));
}

#[test]
fn rejects_a_zero_quaternion() {
    let mut zero = BODY;
    zero.quat_nb = [0.0; 4];
    let saved = Snapshot::new(zero, clock(0, 0, 1));
    assert_eq!(saved, Err(SimError::QuaternionDegenerate));

    let mut scaled = BODY;
    scaled.quat_nb = [2.0, 0.0, 0.0, 0.0];
    let restored = Snapshot::new(scaled, clock(0, 0, 1)).map(Snapshot::restore);
    assert_eq!(restored, Ok((scaled, clock(0, 0, 1))));

    zero.pos_ned[0] = f64::NAN;
    let saved = Snapshot::new(zero, clock(0, 0, 1));
    assert_eq!(saved, Err(SimError::NonFiniteState));
}
