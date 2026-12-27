#![forbid(unsafe_code)]

use sixdof_cli::{
    record_local, replay_local, AdapterError, AdapterFailure, ControllerAdapter, LocalDecision,
    LocalTranscript, ReplayError, ReplayFailure, Scenario, Simulation,
};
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

#[test]
fn replays_the_transcript_with_no_controller() {
    let mut live = fixture();
    let mut live_adapter = ControllerAdapter::new(live.clock.tick);
    let transcript = record_local(
        &mut live,
        &mut live_adapter,
        DURATION_NS,
        decide,
        acknowledge,
    )
    .unwrap();

    let mut replayed = fixture();
    let mut replay_adapter = ControllerAdapter::new(replayed.clock.tick);
    replay_local(&mut replayed, &mut replay_adapter, DURATION_NS, &transcript).unwrap();

    assert_eq!(replayed.clock, live.clock);
    assert_eq!(replayed.body, live.body);
    assert_eq!(replay_adapter.tick(), live_adapter.tick());
    assert_eq!(replay_adapter.responses(), INPUTS.len() as u64);
    assert_eq!(replay_adapter.pending(), None);
}

fn transcript_without_middle() -> LocalTranscript<u64> {
    let mut simulation = fixture();
    let mut adapter = ControllerAdapter::new(simulation.clock.tick);
    let recorded = record_local(
        &mut simulation,
        &mut adapter,
        DURATION_NS,
        decide,
        acknowledge,
    )
    .unwrap();
    let mut transcript = LocalTranscript::new();
    for (index, decision) in recorded.records().iter().cloned().enumerate() {
        if index != 1 {
            transcript.push(decision);
        }
    }
    transcript
}

#[test]
fn missing_record_stops_at_the_first_unmatched_tick() {
    let transcript = transcript_without_middle();
    let mut simulation = fixture();
    let mut adapter = ControllerAdapter::new(simulation.clock.tick);
    let error = replay_local(&mut simulation, &mut adapter, DURATION_NS, &transcript).unwrap_err();
    let expected_time_ns = START_NS + STEP_NS;
    let found_time_ns = START_NS + 2 * STEP_NS;
    assert_eq!(
        error,
        ReplayError {
            last_completed_tick: 1,
            failure: ReplayFailure::UnmatchedTick {
                expected_tick: 1,
                found_tick: 2,
                expected_time_ns,
                found_time_ns,
            },
        }
    );
    assert_eq!(simulation.clock.tick, 1);
    assert_eq!(simulation.clock.time_ns, expected_time_ns);
    let report = error.to_string();
    assert!(report.contains(&expected_time_ns.to_string()));
    assert!(report.contains(&found_time_ns.to_string()));
}

#[test]
fn truncated_transcript_reports_both_time_values() {
    let mut live = fixture();
    let mut live_adapter = ControllerAdapter::new(live.clock.tick);
    let recorded = record_local(
        &mut live,
        &mut live_adapter,
        DURATION_NS,
        decide,
        acknowledge,
    )
    .unwrap();
    let mut transcript = LocalTranscript::new();
    transcript.push(recorded.records()[0].clone());
    transcript.push(recorded.records()[1].clone());

    let mut simulation = fixture();
    let mut adapter = ControllerAdapter::new(simulation.clock.tick);
    let error = replay_local(&mut simulation, &mut adapter, DURATION_NS, &transcript).unwrap_err();
    let expected_time_ns = START_NS + 2 * STEP_NS;
    let found_time_ns = START_NS + STEP_NS;
    assert_eq!(
        error.failure,
        ReplayFailure::MissingRecord {
            tick: 2,
            expected_time_ns,
            found_time_ns,
        }
    );
    assert_eq!(error.last_completed_tick, 2);
    assert_eq!(simulation.clock.tick, 2);
    let report = error.to_string();
    assert!(report.contains(&expected_time_ns.to_string()));
    assert!(report.contains(&found_time_ns.to_string()));
}

fn fixture_from_zero(time_step_ms: u64) -> Simulation {
    let scenario = Scenario::from_toml(&format!(
        r#"
seed = 42
start_time = {{ value = 0, unit = "s" }}
time_step = {{ value = {time_step_ms}, unit = "ms" }}
sensors = [{{ id = "imu", period = {{ value = 100, unit = "ms" }} }}]
"#
    ))
    .unwrap();
    Simulation::free_fall(&scenario).unwrap()
}

#[test]
fn a_record_from_another_time_step_is_rejected() {
    let mut live = fixture_from_zero(100);
    let mut live_adapter = ControllerAdapter::new(live.clock.tick);
    let transcript = record_local(
        &mut live,
        &mut live_adapter,
        DURATION_NS,
        decide,
        acknowledge,
    )
    .unwrap();

    let mut simulation = fixture_from_zero(50);
    let mut adapter = ControllerAdapter::new(simulation.clock.tick);
    let result = replay_local(&mut simulation, &mut adapter, DURATION_NS / 2, &transcript);

    assert_eq!(
        result,
        Err(ReplayError {
            last_completed_tick: 1,
            failure: ReplayFailure::UnmatchedTick {
                expected_tick: 1,
                found_tick: 1,
                expected_time_ns: 50_000_000,
                found_time_ns: 100_000_000,
            },
        })
    );
    assert_eq!(simulation.clock.tick, 1);
}

#[test]
fn a_single_record_from_another_time_step_is_rejected() {
    let mut live = fixture_from_zero(100);
    let mut live_adapter = ControllerAdapter::new(live.clock.tick);
    let transcript =
        record_local(&mut live, &mut live_adapter, STEP_NS, decide, acknowledge).unwrap();

    let mut simulation = fixture_from_zero(50);
    let mut adapter = ControllerAdapter::new(simulation.clock.tick);
    let result = replay_local(&mut simulation, &mut adapter, STEP_NS / 2, &transcript);

    assert_eq!(
        result,
        Err(ReplayError {
            last_completed_tick: 1,
            failure: ReplayFailure::UnmatchedTick {
                expected_tick: 1,
                found_tick: 1,
                expected_time_ns: 50_000_000,
                found_time_ns: 100_000_000,
            },
        })
    );
    assert_eq!(simulation.clock.tick, 1);
}

#[test]
fn leftover_records_are_a_typed_error() {
    let mut live = fixture();
    let mut adapter = ControllerAdapter::new(live.clock.tick);
    let mut transcript =
        record_local(&mut live, &mut adapter, DURATION_NS, decide, acknowledge).unwrap();
    let replay = |transcript: &LocalTranscript<u64>, duration_ns| {
        let mut simulation = fixture();
        let mut adapter = ControllerAdapter::new(simulation.clock.tick);
        replay_local(&mut simulation, &mut adapter, duration_ns, transcript)
    };
    let unused = |last_completed_tick| {
        Err(ReplayError {
            last_completed_tick,
            failure: ReplayFailure::UnusedRecords { remaining: 1 },
        })
    };

    assert_eq!(replay(&transcript, 2 * STEP_NS), unused(2));
    transcript.push(transcript.records()[2].clone());
    assert_eq!(replay(&transcript, DURATION_NS), unused(3));
}

fn transcript_with_ack(changed: usize, ack_tick: u64) -> LocalTranscript<u64> {
    let mut live = fixture();
    let mut adapter = ControllerAdapter::new(live.clock.tick);
    let recorded = record_local(&mut live, &mut adapter, DURATION_NS, decide, acknowledge).unwrap();
    let mut transcript = LocalTranscript::new();
    for (index, mut decision) in recorded.records().iter().cloned().enumerate() {
        if index == changed {
            decision.ack = Ack { tick: ack_tick };
        }
        transcript.push(decision);
    }
    transcript
}

#[test]
fn an_acknowledgment_from_another_tick_is_rejected_before_issue() {
    for (index, ack_tick) in [(2, 1), (1, 0), (0, 5)] {
        let transcript = transcript_with_ack(index, ack_tick);
        let mut simulation = fixture();
        let mut adapter = ControllerAdapter::new(simulation.clock.tick);
        let result = replay_local(&mut simulation, &mut adapter, DURATION_NS, &transcript);

        let tick = index as u64;
        let time_ns = START_NS + tick * STEP_NS;
        let failure = ReplayFailure::UnmatchedTick {
            expected_tick: tick,
            found_tick: ack_tick,
            expected_time_ns: time_ns,
            found_time_ns: time_ns,
        };
        let expected = ReplayError {
            last_completed_tick: tick,
            failure,
        };
        assert_eq!(result, Err(expected), "record {index}");
        assert_eq!(simulation.clock.tick, tick);
        assert_eq!(adapter.pending(), None);
        assert_eq!(adapter.responses(), tick);
    }
}

#[test]
fn a_pushed_record_clears_the_recorded_end_time() {
    let mut live = fixture();
    let mut adapter = ControllerAdapter::new(live.clock.tick);
    let mut transcript =
        record_local(&mut live, &mut adapter, DURATION_NS, decide, acknowledge).unwrap();
    transcript.push(LocalDecision {
        tick: 3,
        time_ns: START_NS + 3 * STEP_NS,
        input: 40,
        ack: Ack { tick: 3 },
    });

    let mut simulation = fixture();
    let mut adapter = ControllerAdapter::new(simulation.clock.tick);
    let result = replay_local(&mut simulation, &mut adapter, 4 * STEP_NS, &transcript);

    assert_eq!(result, Ok(()));
    assert_eq!(simulation.clock.tick, 4);
    assert_eq!(simulation.clock.time_ns, START_NS + 4 * STEP_NS);
}

#[test]
fn replay_leaves_an_adapter_at_another_tick_to_report_a_clock_mismatch() {
    let transcript = transcript_with_ack(0, 0);
    let mut simulation = fixture();
    let mut adapter = ControllerAdapter::new(5);
    let result = replay_local(&mut simulation, &mut adapter, DURATION_NS, &transcript);

    let mismatch = AdapterError {
        last_completed_tick: 5,
        failure: AdapterFailure::ClockMismatch {
            expected: 5,
            received: 0,
        },
    };
    let expected = ReplayError {
        last_completed_tick: 0,
        failure: ReplayFailure::Adapter(mismatch),
    };
    assert_eq!(result, Err(expected));
    assert_eq!(simulation.clock.tick, 0);
    assert_eq!(simulation.clock.time_ns, START_NS);
    assert_eq!(adapter.tick(), 5);
    assert_eq!(adapter.responses(), 0);
}

#[test]
fn recording_reports_a_stale_acknowledgment_as_unmatched() {
    let mut simulation = fixture();
    let mut adapter = ControllerAdapter::new(simulation.clock.tick);
    let stale = |tick: u64| acknowledge(tick.saturating_sub(1));
    let result = record_local(&mut simulation, &mut adapter, DURATION_NS, decide, stale);

    let time_ns = START_NS + STEP_NS;
    let failure = ReplayFailure::UnmatchedTick {
        expected_tick: 1,
        found_tick: 0,
        expected_time_ns: time_ns,
        found_time_ns: time_ns,
    };
    let expected = ReplayError {
        last_completed_tick: 1,
        failure,
    };
    assert_eq!(result, Err(expected));
    assert_eq!(simulation.clock.tick, 1);
    assert_eq!(simulation.clock.time_ns, time_ns);
    assert_eq!(adapter.responses(), 1);
    assert_eq!(adapter.pending(), Some(&20));
}

#[test]
fn recording_reports_a_future_acknowledgment_as_unmatched() {
    for adapter_tick in [0, 5] {
        let mut simulation = fixture();
        let mut adapter = ControllerAdapter::new(adapter_tick);
        let future = |tick: u64| acknowledge(tick + 5);
        let result = record_local(&mut simulation, &mut adapter, DURATION_NS, decide, future);

        let failure = ReplayFailure::UnmatchedTick {
            expected_tick: 0,
            found_tick: 5,
            expected_time_ns: START_NS,
            found_time_ns: START_NS,
        };
        let expected = ReplayError {
            last_completed_tick: 0,
            failure,
        };
        assert_eq!(result, Err(expected), "adapter tick {adapter_tick}");
        assert_eq!(simulation.clock.tick, 0);
        assert_eq!(simulation.clock.time_ns, START_NS);
        assert_eq!(adapter.responses(), 0);
        assert_eq!(adapter.pending(), Some(&10));
    }
}
