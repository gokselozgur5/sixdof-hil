#![forbid(unsafe_code)]

use sixdof_cli::{AdapterError, AdapterFailure, ControllerAdapter, Scenario, Simulation};
use sixdof_hil_proto::ack::Ack;

const STEP_NS: u64 = 100_000_000;
const START_NS: u64 = 2_000_000_000;
const INITIAL: [u64; 3] = [10, 20, 30];
const EXPECTED_TICKS: [u64; 3] = [1, 2, 3];
const EXPECTED_TIME_NS: u64 = START_NS + 3 * STEP_NS;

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
fn adapter_fixture_starts_the_known_initial_sequence() {
    let simulation = fixture();
    assert_eq!(INITIAL, [10, 20, 30]);
    assert_eq!(simulation.clock.tick, 0);
    assert_eq!(simulation.clock.time_ns, START_NS);
    assert_eq!(simulation.clock.dt_ns, STEP_NS);
}

fn replay_initial(simulation: &mut Simulation) -> (Vec<u64>, Vec<u64>) {
    let mut adapter = ControllerAdapter::new(simulation.clock.tick);
    let mut released = Vec::new();
    let mut ticks = Vec::new();
    for command in INITIAL {
        adapter.issue(command).unwrap();
        let response = adapter
            .complete_step(
                simulation,
                Some(Ack {
                    tick: adapter.tick(),
                }),
            )
            .unwrap()
            .unwrap();
        released.push(response);
        ticks.push(adapter.tick());
    }
    (released, ticks)
}

#[test]
fn known_initial_sequence_matches_independent_ticks() {
    let mut simulation = fixture();
    let (released, ticks) = replay_initial(&mut simulation);
    assert_eq!(released, INITIAL);
    assert_eq!(ticks, EXPECTED_TICKS);
    assert_eq!(simulation.clock.tick, 3);
    assert_eq!(simulation.clock.time_ns, EXPECTED_TIME_NS);
}

#[test]
fn interrupt_leaves_the_pending_command_and_clock() {
    let mut simulation = fixture();
    let mut adapter = ControllerAdapter::new(simulation.clock.tick);
    adapter.issue(INITIAL[0]).unwrap();
    let timeout = adapter.complete_step(&mut simulation, None).unwrap_err();
    assert_eq!(
        timeout,
        AdapterError {
            last_completed_tick: 0,
            failure: AdapterFailure::Timeout,
        }
    );
    assert_eq!(adapter.pending(), Some(&INITIAL[0]));
    assert_eq!(adapter.tick(), 0);
    assert_eq!(simulation.clock.tick, 0);
    assert_eq!(simulation.clock.time_ns, START_NS);
}
