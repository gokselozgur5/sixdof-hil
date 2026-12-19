use sixdof_dynamics::{MassProperties, RigidBody6Dof, SimClock, Wrench};

const STEPS: usize = 16;
const DT_NS: u64 = 10_000_000;

fn wrench_history() -> [Wrench; STEPS] {
    let mut seed = 0x1234_5678_9abc_def0_u64;
    let mut component = || {
        seed ^= seed << 13;
        seed ^= seed >> 7;
        seed ^= seed << 17;
        f64::from((seed >> 56) as u8) / 128.0 - 1.0
    };
    std::array::from_fn(|_| Wrench {
        force_b: std::array::from_fn(|_| component()),
        torque_b: std::array::from_fn(|_| component()),
    })
}

fn replay(inputs: &[Wrench; STEPS]) -> [(RigidBody6Dof, SimClock); STEPS] {
    let mass =
        MassProperties::new(2.0, [[2.0, 0.0, 0.0], [0.0, 3.0, 0.0], [0.0, 0.0, 4.0]]).unwrap();
    let mut state = RigidBody6Dof {
        pos_ned: [0.0; 3],
        vel_b: [0.0; 3],
        quat_nb: [1.0, 0.0, 0.0, 0.0],
        omega_b: [0.0; 3],
    };
    let mut clock = SimClock {
        tick: 0,
        time_ns: 0,
        dt_ns: DT_NS,
    };
    std::array::from_fn(|index| {
        state
            .step(&mut clock, &mass, inputs[index], [0.0; 3])
            .unwrap_or_else(|error| panic!("input {index}: {error:?}"));
        (state, clock)
    })
}

#[test]
fn replay_records_the_clock_after_each_input() {
    for (index, (_, clock)) in replay(&wrench_history()).into_iter().enumerate() {
        let tick = index as u64 + 1;
        let actual = (clock.tick, clock.time_ns, clock.dt_ns);
        assert_eq!(actual, (tick, tick * DT_NS, DT_NS), "input {index}");
    }
}
