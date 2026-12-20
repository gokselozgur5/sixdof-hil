use sixdof_cli::{ControllerAdapter, Scenario, Simulation};
use sixdof_hil_proto::ack::Ack;

const STEP_NS: u64 = 100_000_000;
const START_NS: u64 = 2_000_000_000;
const TRANSCRIPT: [u64; 3] = [10, 20, 30];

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
fn transcript_replay_yields_one_response_per_accepted_step() {
    let mut simulation = fixture();
    let mut adapter = ControllerAdapter::new(simulation.clock.tick);
    let mut responses = Vec::new();

    for (index, command) in TRANSCRIPT.iter().copied().enumerate() {
        adapter.issue(command).unwrap();
        let response = adapter
            .complete_step(&mut simulation, Some(Ack { tick: index as u64 }))
            .unwrap();
        assert_eq!(response, Some(command));
        responses.push(response.unwrap());
        assert_eq!(adapter.responses(), index as u64 + 1);
        assert_eq!(adapter.tick(), index as u64 + 1);
        assert_eq!(simulation.clock.tick, index as u64 + 1);
        assert_eq!(adapter.pending(), None);
    }

    assert_eq!(responses, TRANSCRIPT);
    assert_eq!(adapter.responses(), TRANSCRIPT.len() as u64);
    assert_eq!(simulation.clock.time_ns, START_NS + 3 * STEP_NS);

    let stale = adapter.accept(Ack { tick: 2 }).unwrap();
    assert_eq!(stale, None);
    assert_eq!(adapter.responses(), TRANSCRIPT.len() as u64);
}
