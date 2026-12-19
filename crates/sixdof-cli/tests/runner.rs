use sixdof_cli::{run, Scenario, Simulation};
use sixdof_hil_proto::ack::Ack;

const STEP_NS: u64 = 100_000_000;
const START_NS: u64 = 2_000_000_000;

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

fn acknowledge(tick: u64) -> Option<Ack> {
    Some(Ack { tick })
}

#[test]
fn stops_at_exact_duration_and_repeats_deterministically() {
    let mut first = fixture();
    let mut ticks = Vec::new();
    run(&mut first, 3 * STEP_NS, |tick| {
        ticks.push(tick);
        acknowledge(tick)
    })
    .unwrap();

    assert_eq!(ticks, [0, 1, 2]);
    assert_eq!(first.clock.tick, 3);
    assert_eq!(first.clock.time_ns, START_NS + 3 * STEP_NS);
    assert!((first.body.pos_ned[2] - 0.5 * 9.81 * 0.3_f64.powi(2)).abs() < 1e-12);

    let mut repeat = fixture();
    run(&mut repeat, 3 * STEP_NS, acknowledge).unwrap();
    assert_eq!(first.clock, repeat.clock);
    assert_eq!(first.body, repeat.body);
}
