use sixdof_dynamics::{RigidBody6Dof, SimClock, SimError, Snapshot};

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
