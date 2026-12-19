use sixdof_cli::{run, RunError, RunFailure, Scenario, Simulation};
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

#[test]
fn dropped_first_or_later_reply_preserves_progress_and_allows_retry() {
    let mut expected = fixture();
    run(&mut expected, 3 * STEP_NS, acknowledge).unwrap();

    for dropped_tick in [0, 2] {
        let mut interrupted = fixture();
        let mut ticks = Vec::new();
        let error = run(&mut interrupted, 3 * STEP_NS, |tick| {
            ticks.push(tick);
            (tick != dropped_tick).then_some(Ack { tick })
        })
        .unwrap_err();

        assert_eq!(ticks, (0..=dropped_tick).collect::<Vec<_>>());
        assert_eq!(
            error,
            RunError {
                last_completed_tick: dropped_tick,
                failure: RunFailure::MissingAck,
            }
        );

        let mut prefix = fixture();
        run(&mut prefix, dropped_tick * STEP_NS, acknowledge).unwrap();
        assert_eq!(interrupted.clock, prefix.clock);
        assert_eq!(interrupted.body, prefix.body);

        run(&mut interrupted, (3 - dropped_tick) * STEP_NS, acknowledge).unwrap();
        assert_eq!(interrupted.clock, expected.clock);
        assert_eq!(interrupted.body, expected.body);
    }
}

#[test]
fn validates_duration_and_clock_bounds_before_requesting_a_reply() {
    let mut simulation = fixture();
    run(&mut simulation, 0, |_| {
        panic!("zero duration requested a reply")
    })
    .unwrap();
    assert_eq!(simulation.clock.tick, 0);
    assert_eq!(simulation.clock.time_ns, START_NS);

    let base_clock = simulation.clock;
    let body = simulation.body;
    for (tick, time_ns, duration, expected) in [
        (0, START_NS, STEP_NS + 1, RunFailure::UnalignedDuration),
        (0, u64::MAX, STEP_NS, RunFailure::ClockOverflow),
        (u64::MAX, START_NS, STEP_NS, RunFailure::ClockOverflow),
    ] {
        simulation.clock = sixdof_dynamics::SimClock {
            tick,
            time_ns,
            ..base_clock
        };
        let clock = simulation.clock;
        let error = run(&mut simulation, duration, |_| {
            panic!("invalid bounds requested a reply")
        })
        .unwrap_err();
        assert_eq!(error.last_completed_tick, tick);
        assert_eq!(error.failure, expected);
        assert_eq!(simulation.clock, clock);
        assert_eq!(simulation.body, body);
    }
}

#[test]
fn mismatched_replies_and_failed_dynamics_leave_the_tick_unchanged() {
    let mut simulation = fixture();
    run(&mut simulation, STEP_NS, acknowledge).unwrap();

    let clock = simulation.clock;
    let body = simulation.body;
    for received in [clock.tick - 1, clock.tick + 1] {
        let error = run(&mut simulation, STEP_NS, |_| acknowledge(received)).unwrap_err();
        assert_eq!(error.last_completed_tick, clock.tick);
        assert_eq!(error.failure, RunFailure::UnexpectedAck { received });
        assert_eq!(simulation.clock, clock);
        assert_eq!(simulation.body, body);
    }

    simulation.body.quat_nb = [0.0; 4];
    let invalid_body = simulation.body;
    let error = run(&mut simulation, STEP_NS, acknowledge).unwrap_err();
    assert_eq!(error.last_completed_tick, clock.tick);
    assert_eq!(
        error.failure,
        RunFailure::Dynamics(sixdof_dynamics::SimError::QuaternionDegenerate)
    );
    assert_eq!(simulation.clock, clock);
    assert_eq!(simulation.body, invalid_body);
}
