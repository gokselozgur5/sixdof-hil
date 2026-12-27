#![forbid(unsafe_code)]

use std::{fs, io, path::Path};

use sixdof_cli::{
    replay_local, write_resumable_batch, ConfigError, ControllerAdapter, LocalDecision,
    LocalTranscript, ReplayError, ReplayFailure, Scenario, Simulation,
};
use sixdof_hil_proto::ack::Ack;

#[test]
fn every_library_forbids_unsafe_code() {
    let crates = Path::new(env!("CARGO_MANIFEST_DIR")).parent().unwrap();
    let mut libraries = 0;
    for entry in fs::read_dir(crates).unwrap() {
        let library = entry.unwrap().path().join("src/lib.rs");
        if !library.is_file() {
            continue;
        }
        let source = fs::read_to_string(&library).unwrap();
        assert!(
            source.lines().any(|line| line == "#![forbid(unsafe_code)]"),
            "{} lacks the unsafe-code ban",
            library.display()
        );
        libraries += 1;
    }
    assert!(libraries >= 8, "found only {libraries} libraries");
}

fn scenario_json(seed: &str, start_s: u64, step_ms: u64) -> String {
    format!(
        r#"{{"seed":{seed},"start_time":{{"value":{start_s},"unit":"s"}},"time_step":{{"value":{step_ms},"unit":"ms"}},"sensors":[{{"id":"imu","period":{{"value":100,"unit":"ms"}}}}]}}"#
    )
}

#[test]
fn malformed_scenarios_return_typed_errors() {
    let valid = scenario_json("42", 2, 100);
    assert!(Scenario::from_json(&valid).is_ok(), "{valid}");
    for end in 0..valid.len() {
        let input = &valid[..end];
        let result = Scenario::from_json(input);
        assert!(matches!(result, Err(ConfigError::Json(_))), "{input}");
    }

    let input = scenario_json(r#""+5""#, 2, 100);
    let result = Scenario::from_json(&input);
    assert!(matches!(result, Err(ConfigError::InvalidSeed)), "{input}");
    let input = scenario_json("42", 2, 0);
    let result = Scenario::from_json(&input);
    assert!(matches!(result, Err(ConfigError::ZeroTimeStep)), "{input}");
    let input = scenario_json("42", u64::MAX, 100);
    let result = Scenario::from_json(&input);
    assert!(matches!(result, Err(ConfigError::TimeOverflow)), "{input}");
}

#[test]
fn rejected_recording_keeps_the_state_of_the_last_accepted_record() {
    let scenario = Scenario::from_json(&scenario_json("42", 2, 100)).unwrap();
    let record = |tick: u64| LocalDecision {
        tick,
        time_ns: 2_000_000_000 + tick * 100_000_000,
        input: 10_u64,
        ack: Ack { tick },
    };
    let replay = |ticks: &[u64], steps: u64| {
        let mut transcript = LocalTranscript::new();
        ticks.iter().for_each(|&tick| transcript.push(record(tick)));
        let mut simulation = Simulation::free_fall(&scenario).unwrap();
        let mut adapter = ControllerAdapter::new(0);
        let duration_ns = steps * 100_000_000;
        let result = replay_local(&mut simulation, &mut adapter, duration_ns, &transcript);
        (result, simulation.snapshot())
    };

    let (accepted, expected) = replay(&[0], 1);
    assert_eq!(accepted, Ok(()));
    let (rejected, snapshot) = replay(&[0, 2], 2);
    let failure = ReplayFailure::UnmatchedTick {
        expected_tick: 1,
        found_tick: 2,
        expected_time_ns: 2_100_000_000,
        found_time_ns: 2_200_000_000,
    };
    let error = ReplayError {
        last_completed_tick: 1,
        failure,
    };
    assert_eq!(rejected, Err(error));
    assert_eq!(snapshot, expected);
}

#[test]
fn truncated_checkpoint_case_is_rejected_before_any_replay() {
    let scenario = Scenario::from_json(&scenario_json("42", 2, 100)).unwrap();
    let directory = std::env::temp_dir().join(format!("safety-{}", std::process::id()));
    let run =
        |output: &mut Vec<u8>| write_resumable_batch(&scenario, 100_000_000, 2, &directory, output);
    run(&mut Vec::new()).unwrap();
    let case_0 = directory.join("case-0.json");
    let case_1 = directory.join("case-1.json");
    fs::remove_file(&case_1).unwrap();
    fs::write(&case_0, "{").unwrap();

    let mut output = Vec::new();
    let error = run(&mut output).unwrap_err();
    assert_eq!(error.kind(), io::ErrorKind::UnexpectedEof, "{error}");
    assert!(output.is_empty());
    assert_eq!(fs::read(&case_0).unwrap(), b"{");
    assert!(!case_1.exists());
    fs::remove_dir_all(&directory).unwrap();
}
