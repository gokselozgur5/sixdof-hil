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

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct RunAck {
    run: u64,
    tick: u64,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum StubFailure {
    StaleRun { expected: u64, received: u64 },
    Adapter(AdapterError),
}

#[derive(Debug)]
struct LocalStub {
    run: u64,
    adapter: ControllerAdapter<u64>,
}

impl LocalStub {
    fn start(tick: u64) -> Self {
        Self {
            run: 1,
            adapter: ControllerAdapter::new(tick),
        }
    }

    fn restart(&mut self) {
        self.run += 1;
        self.adapter = ControllerAdapter::new(0);
    }

    fn complete_step(
        &mut self,
        simulation: &mut Simulation,
        ack: RunAck,
    ) -> Result<Option<u64>, StubFailure> {
        if ack.run != self.run {
            return Err(StubFailure::StaleRun {
                expected: self.run,
                received: ack.run,
            });
        }
        self.adapter
            .complete_step(simulation, Some(Ack { tick: ack.tick }))
            .map_err(StubFailure::Adapter)
    }
}

fn first_mismatch(left: &[u64], right: &[u64]) -> Option<usize> {
    left.iter()
        .zip(right)
        .position(|(sample, other)| sample != other)
        .or_else(|| (left.len() != right.len()).then_some(left.len().min(right.len())))
}

fn replay_initial(stub: &mut LocalStub, simulation: &mut Simulation) -> (Vec<u64>, Vec<u64>) {
    let mut released = Vec::new();
    let mut ticks = Vec::new();
    for command in INITIAL {
        stub.adapter.issue(command).unwrap();
        let response = stub
            .complete_step(
                simulation,
                RunAck {
                    run: stub.run,
                    tick: stub.adapter.tick(),
                },
            )
            .unwrap()
            .unwrap();
        released.push(response);
        ticks.push(stub.adapter.tick());
    }
    (released, ticks)
}

#[test]
fn known_initial_sequence_matches_independent_ticks() {
    let mut simulation = fixture();
    let mut stub = LocalStub::start(simulation.clock.tick);
    let (released, ticks) = replay_initial(&mut stub, &mut simulation);
    assert_eq!(stub.run, 1);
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

#[test]
fn restart_after_interrupt_replays_the_known_initial_sequence() {
    let mut simulation = fixture();
    let mut stub = LocalStub::start(simulation.clock.tick);
    stub.adapter.issue(INITIAL[0]).unwrap();
    stub.adapter
        .complete_step(&mut simulation, None)
        .unwrap_err();
    stub.restart();
    assert_eq!(stub.run, 2);
    assert_eq!(stub.adapter.pending(), None);
    assert_eq!(stub.adapter.tick(), 0);

    let (released, ticks) = replay_initial(&mut stub, &mut simulation);
    assert_eq!(released, INITIAL);
    assert_eq!(ticks, EXPECTED_TICKS);
    assert_eq!(stub.run, 2);
    assert_eq!(simulation.clock.time_ns, EXPECTED_TIME_NS);
}

#[test]
fn late_prior_session_ack_is_refused_and_new_run_is_retained() {
    let mut simulation = fixture();
    let mut stub = LocalStub::start(simulation.clock.tick);
    stub.adapter.issue(INITIAL[0]).unwrap();
    stub.adapter
        .complete_step(&mut simulation, None)
        .unwrap_err();
    stub.restart();
    stub.adapter.issue(INITIAL[0]).unwrap();

    let refused = stub.complete_step(&mut simulation, RunAck { run: 1, tick: 0 });
    assert_eq!(
        refused,
        Err(StubFailure::StaleRun {
            expected: 2,
            received: 1,
        })
    );
    assert_eq!(stub.run, 2);
    assert_eq!(stub.adapter.pending(), Some(&INITIAL[0]));
    assert_eq!(stub.adapter.tick(), 0);
    assert_eq!(simulation.clock.tick, 0);

    let first = stub
        .complete_step(&mut simulation, RunAck { run: 2, tick: 0 })
        .unwrap();
    assert_eq!(first, Some(INITIAL[0]));
    stub.adapter.issue(INITIAL[1]).unwrap();
    stub.complete_step(&mut simulation, RunAck { run: 2, tick: 1 })
        .unwrap();
    stub.adapter.issue(INITIAL[2]).unwrap();
    stub.complete_step(&mut simulation, RunAck { run: 2, tick: 2 })
        .unwrap();
    assert_eq!(stub.run, 2);
    assert_eq!(stub.adapter.tick(), 3);
    assert_eq!(simulation.clock.time_ns, EXPECTED_TIME_NS);
}

fn replay_commands(commands: [u64; 3]) -> Vec<u64> {
    let mut simulation = fixture();
    let mut stub = LocalStub::start(simulation.clock.tick);
    stub.adapter.issue(INITIAL[0]).unwrap();
    stub.adapter
        .complete_step(&mut simulation, None)
        .unwrap_err();
    stub.restart();
    let mut released = Vec::new();
    for command in commands {
        stub.adapter.issue(command).unwrap();
        released.push(
            stub.complete_step(
                &mut simulation,
                RunAck {
                    run: stub.run,
                    tick: stub.adapter.tick(),
                },
            )
            .unwrap()
            .unwrap(),
        );
    }
    released
}

#[test]
fn recovered_replay_keeps_the_smallest_mismatch() {
    let recovered = replay_commands(INITIAL);
    assert_eq!(recovered, INITIAL);
    assert_eq!(first_mismatch(&recovered, &INITIAL), None);

    let mut changed = INITIAL;
    changed[2] = 40;
    assert_eq!(first_mismatch(&replay_commands(changed), &INITIAL), Some(2));
    changed[0] = 40;
    assert_eq!(first_mismatch(&replay_commands(changed), &INITIAL), Some(0));
}
