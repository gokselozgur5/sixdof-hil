#![forbid(unsafe_code)]

use sixdof_cli::{record_local, ControllerAdapter, LocalDecision, Scenario, Simulation};
use sixdof_hil_proto::ack::Ack;

const STEP_NS: u64 = 100_000_000;
const START_NS: u64 = 2_000_000_000;
const INPUTS: [u64; 3] = [10, 20, 30];
const DURATION_NS: u64 = 3 * STEP_NS;

fn fixture() -> Simulation {
    let scenario = Scenario::from_toml(
        r#"
seed = 42
start_time = { value = 2, unit = "s" }
time_step = { value = 100, unit = "ms" }
sensors = [{ id = "imu", period = { value = 100, unit = "ms" } }]
"#,
    )
    .unwrap();
    Simulation::free_fall(&scenario).unwrap()
}

#[test]
fn local_replay_fixture_starts_at_the_known_clock() {
    let simulation = fixture();
    assert_eq!(INPUTS, [10, 20, 30]);
    assert_eq!(simulation.clock.tick, 0);
    assert_eq!(simulation.clock.time_ns, START_NS);
    assert_eq!(simulation.clock.dt_ns, STEP_NS);
    let adapter = ControllerAdapter::<u64>::new(simulation.clock.tick);
    assert_eq!(adapter.tick(), 0);
}

fn decide(tick: u64) -> u64 {
    INPUTS[tick as usize]
}

fn acknowledge(tick: u64) -> Option<Ack> {
    Some(Ack { tick })
}

#[test]
fn captures_tick_input_and_acknowledgment_in_simulation_order() {
    let mut simulation = fixture();
    let mut adapter = ControllerAdapter::new(simulation.clock.tick);
    let transcript = record_local(
        &mut simulation,
        &mut adapter,
        DURATION_NS,
        decide,
        acknowledge,
    )
    .unwrap();

    let expected: Vec<_> = INPUTS
        .iter()
        .copied()
        .enumerate()
        .map(|(index, input)| LocalDecision {
            tick: index as u64,
            time_ns: START_NS + index as u64 * STEP_NS,
            input,
            ack: Ack { tick: index as u64 },
        })
        .collect();
    assert_eq!(transcript.records(), expected);
    assert_eq!(simulation.clock.tick, 3);
    assert_eq!(simulation.clock.time_ns, START_NS + DURATION_NS);
}
