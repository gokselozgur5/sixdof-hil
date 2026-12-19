use sixdof_cli::{run_batch, CaseManifest, Scenario};

const STEP_NS: u64 = 100_000_000;

fn scenario() -> Scenario {
    Scenario::from_toml(
        r#"
seed = 42
start_time = { value = 2, unit = "s" }
time_step = { value = 100, unit = "ms" }
sensors = [{ id = "imu", period = { value = 100, unit = "ms" } }]
"#,
    )
    .unwrap()
}

#[test]
fn batches_use_stable_seeds_and_report_in_index_order() {
    let scenario = scenario();
    let cases = [0, 1, 2].map(|index| CaseManifest::new(scenario.seed, index, 2 * STEP_NS));
    assert_eq!(
        cases.map(|case| case.seed),
        [
            0xa759_ea27_d472_7622,
            0xbdd7_3226_2feb_6e95,
            0x28ef_e333_b266_f103
        ]
    );

    let sorted = run_batch(&scenario, cases);
    let reordered = run_batch(&scenario, [cases[2], cases[0], cases[1]]);
    assert_eq!(reordered, sorted);
    for (report, case) in sorted.iter().zip(cases) {
        assert_eq!(report.manifest, case);
        let state = report.outcome.unwrap();
        assert_eq!((state.tick, state.time_ns), (2, 2_200_000_000));
    }
    assert_ne!(
        sorted[0].outcome.unwrap().position_ned[0],
        sorted[1].outcome.unwrap().position_ned[0]
    );
}

#[test]
fn failed_case_replays_from_its_reported_manifest() {
    use sixdof_cli::{replay_case, RunError, RunFailure};

    let mut scenario = scenario();
    scenario.clock.tick = 7;
    let good = CaseManifest::new(scenario.seed, 0, STEP_NS);
    let bad = CaseManifest::new(scenario.seed, 1, STEP_NS + 1);
    let reports = run_batch(&scenario, [bad, good]);

    assert_eq!(reports[0].outcome.unwrap().tick, 8);
    let expected = RunError {
        last_completed_tick: 7,
        failure: RunFailure::UnalignedDuration,
    };
    assert_eq!(reports[1].outcome, Err(expected));

    let json = serde_json::to_value(&reports).unwrap();
    assert_eq!(
        json[1]["outcome"]["Err"],
        serde_json::json!({"last_completed_tick": 7, "kind": "unaligned_duration"})
    );
    let manifest: CaseManifest = serde_json::from_value(json[1]["manifest"].clone()).unwrap();
    assert_eq!(manifest, bad);
    assert_eq!(replay_case(&scenario, manifest), Err(expected));
}

#[test]
fn handles_empty_batches_and_integer_clock_boundaries() {
    use sixdof_cli::{RunError, RunFailure};

    let mut scenario = scenario();
    scenario.clock.tick = u64::MAX - 1;
    scenario.clock.time_ns = u64::MAX - STEP_NS;
    assert!(run_batch(&scenario, []).is_empty());

    let zero = CaseManifest::new(u64::MAX, u64::MAX, 0);
    let reports = run_batch(&scenario, [zero]);
    assert_eq!(reports.len(), 1);
    let state = reports[0].outcome.unwrap();
    assert_eq!(state.tick, u64::MAX - 1);
    assert_eq!(state.time_ns, u64::MAX - STEP_NS);

    let last = CaseManifest {
        duration_ns: STEP_NS,
        ..zero
    };
    let state = run_batch(&scenario, [last])[0].outcome.unwrap();
    assert_eq!((state.tick, state.time_ns), (u64::MAX, u64::MAX));

    let overflow = CaseManifest {
        duration_ns: 2 * STEP_NS,
        ..zero
    };
    assert_eq!(
        run_batch(&scenario, [overflow])[0].outcome,
        Err(RunError {
            last_completed_tick: u64::MAX - 1,
            failure: RunFailure::ClockOverflow,
        })
    );
}

#[test]
fn batch_cli_rejects_unrepresentable_case_count() {
    use std::{
        env, fs,
        process::{self, Command},
        time::{SystemTime, UNIX_EPOCH},
    };

    let nonce = SystemTime::now().duration_since(UNIX_EPOCH).unwrap();
    let dir = env::temp_dir().join(format!("sixdof-cli-{}-{}", process::id(), nonce.as_nanos()));
    let mut builder = fs::DirBuilder::new();
    #[cfg(unix)]
    {
        use std::os::unix::fs::DirBuilderExt;
        builder.mode(0o700);
    }
    builder.create(&dir).unwrap();
    let path = dir.join("scenario.json");
    let fixture = r#"{
        "seed": 42,
        "start_time": {"value": 2, "unit": "s"},
        "time_step": {"value": 100, "unit": "ms"},
        "sensors": [{"id": "imu", "period": {"value": 100, "unit": "ms"}}]
    }"#;
    Scenario::from_json(fixture).unwrap();
    fs::write(&path, fixture).unwrap();

    let output = Command::new(env!("CARGO_BIN_EXE_sixdof-cli"))
        .arg("batch")
        .arg(&path)
        .args(["0", &u64::MAX.to_string()])
        .output();
    fs::remove_file(path).unwrap();
    fs::remove_dir(dir).unwrap();

    let output = output.unwrap();
    let stderr = String::from_utf8(output.stderr).unwrap();
    assert_eq!(output.status.code(), Some(1), "{stderr}");
    assert!(stderr.contains("case count"), "{stderr}");
    assert!(output.stdout.is_empty());
}
