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

fn state_bits(state: RigidBody6Dof) -> ([u64; 3], [u64; 3], [u64; 4], [u64; 3]) {
    (
        state.pos_ned.map(f64::to_bits),
        state.vel_b.map(f64::to_bits),
        state.quat_nb.map(f64::to_bits),
        state.omega_b.map(f64::to_bits),
    )
}

fn first_difference(
    reference: &[(RigidBody6Dof, SimClock); STEPS],
    actual: &[(RigidBody6Dof, SimClock); STEPS],
) -> Option<usize> {
    reference
        .iter()
        .zip(actual)
        .position(|(&(expected, expected_clock), &(state, clock))| {
            expected_clock != clock || state_bits(expected) != state_bits(state)
        })
}

#[test]
fn identical_inputs_reproduce_the_complete_trace() {
    let inputs = wrench_history();
    let reference = replay(&inputs);
    let actual = replay(&inputs);
    if let Some(index) = first_difference(&reference, &actual) {
        panic!(
            "input {index}, expected tick {}: expected {:?}, got {:?}",
            index + 1,
            (state_bits(reference[index].0), reference[index].1),
            (state_bits(actual[index].0), actual[index].1),
        );
    }
}

#[test]
fn perturbed_input_first_changes_its_own_tick() {
    let mut inputs = wrench_history();
    let changed_index = STEPS / 2;
    let reference = replay(&inputs);
    inputs[changed_index].force_b[0] += 1.0;
    let actual = replay(&inputs);

    let difference = first_difference(&reference, &actual);
    assert_eq!(
        difference,
        Some(changed_index),
        "expected a common prefix of {changed_index} samples before the changed input"
    );
    let expected_tick = changed_index as u64 + 1;
    assert_eq!(reference[changed_index].1.tick, expected_tick);
    assert_eq!(actual[changed_index].1.tick, expected_tick);
}

#[test]
fn trace_comparison_detects_signed_zero_at_the_first_sample() {
    let mut reference = replay(&wrench_history());
    reference[0].0.pos_ned[0] = 0.0;
    let mut actual = reference;
    actual[0].0.pos_ned[0] = -0.0;
    assert_eq!(first_difference(&reference, &actual), Some(0));
}
