use std::{
    fs,
    path::PathBuf,
    process::{Command, Output},
    sync::atomic::{AtomicU64, Ordering},
    time::{SystemTime, UNIX_EPOCH},
};

use serde_json::Value;

const SCENARIO: &str = r#"
seed = 42
start_time = { value = 2, unit = "s" }
time_step = { value = 100, unit = "ms" }
sensors = [{ id = "imu", period = { value = 100, unit = "ms" } }]
"#;

struct Fixture(PathBuf);

impl Fixture {
    fn new() -> Self {
        static NEXT_DIRECTORY: AtomicU64 = AtomicU64::new(0);
        let sequence = NEXT_DIRECTORY.fetch_add(1, Ordering::Relaxed);
        let nonce = SystemTime::now().duration_since(UNIX_EPOCH).unwrap();
        let path = std::env::temp_dir().join(format!(
            "resume-{}-{nonce:?}-{sequence}",
            std::process::id()
        ));
        fs::create_dir(&path).unwrap();
        fs::write(path.join("scenario.toml"), SCENARIO).unwrap();
        Self(path)
    }

    fn batch(&self, count: &str, checkpoint: &str) -> Output {
        Command::new(env!("CARGO_BIN_EXE_sixdof-cli"))
            .current_dir(&self.0)
            .args([
                "batch",
                "scenario.toml",
                "100000000",
                count,
                "--checkpoint",
                checkpoint,
            ])
            .output()
            .unwrap()
    }
}

impl Drop for Fixture {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}

#[test]
fn resumes_an_interrupted_sweep_with_original_seeds() {
    let fixture = Fixture::new();
    let baseline = fixture.batch("3", "baseline");
    assert!(baseline.status.success(), "{:?}", baseline);
    let mut expected: Value = serde_json::from_slice(&baseline.stdout).unwrap();

    // Recreate an interrupted directory with only the middle case published.
    let interrupted = fixture.0.join("interrupted");
    fs::create_dir(&interrupted).unwrap();
    fs::copy(
        fixture.0.join("baseline/batch.json"),
        interrupted.join("batch.json"),
    )
    .unwrap();
    // A distinguishable recorded outcome detects accidentally replaying this index.
    expected[1]["outcome"]["Ok"]["tick"] = Value::from(99);
    let mut record: Value =
        serde_json::from_slice(&fs::read(fixture.0.join("baseline/case-1.json")).unwrap()).unwrap();
    record["report"] = Value::String(serde_json::to_string(&expected[1]).unwrap());
    fs::write(
        interrupted.join("case-1.json"),
        serde_json::to_vec(&record).unwrap(),
    )
    .unwrap();

    fs::write(interrupted.join(".pending-123-0"), b"{").unwrap();
    fs::write(
        fixture.0.join("scenario.toml"),
        SCENARIO.replace(r#"value = 2, unit = "s""#, r#"value = 2000, unit = "ms""#),
    )
    .unwrap();

    let resumed = fixture.batch("3", "interrupted");
    assert!(resumed.status.success(), "{:?}", resumed);
    assert_eq!(
        serde_json::from_slice::<Value>(&resumed.stdout).unwrap(),
        expected
    );
    assert!(interrupted.join("case-0.json").is_file());
    assert!(interrupted.join("case-2.json").is_file());
}

#[test]
fn rejects_stale_scenario_and_seed_list_before_running_cases() {
    let fixture = Fixture::new();
    assert!(fixture.batch("3", "saved").status.success());
    let saved = fixture.0.join("saved");
    fs::remove_file(saved.join("case-0.json")).unwrap();

    fs::write(
        fixture.0.join("scenario.toml"),
        SCENARIO.replace("value = 2", "value = 3"),
    )
    .unwrap();
    let stale = fixture.batch("3", "saved");
    assert!(!stale.status.success());
    assert!(String::from_utf8_lossy(&stale.stderr).contains("scenario differs"));
    assert!(stale.stdout.is_empty());
    assert!(!saved.join("case-0.json").exists());

    fs::write(fixture.0.join("scenario.toml"), SCENARIO).unwrap();
    let header = saved.join("batch.json");
    let mut metadata: Value = serde_json::from_slice(&fs::read(&header).unwrap()).unwrap();
    metadata["cases"][2]["seed"] = Value::from(0);
    fs::write(header, serde_json::to_vec(&metadata).unwrap()).unwrap();
    let stale = fixture.batch("3", "saved");
    assert!(!stale.status.success());
    assert!(String::from_utf8_lossy(&stale.stderr).contains("case list differs"));
    assert!(stale.stdout.is_empty());
    assert!(!saved.join("case-0.json").exists());
}

#[test]
fn rejects_another_model_revision_before_running_cases() {
    let fixture = Fixture::new();
    assert!(fixture.batch("2", "saved").status.success());
    let saved = fixture.0.join("saved");
    let missing = saved.join("case-0.json");
    fs::remove_file(&missing).unwrap();
    let header = saved.join("batch.json");
    let mut metadata: Value = serde_json::from_slice(&fs::read(&header).unwrap()).unwrap();
    metadata["model_revision"] = Value::from(sixdof_cli::CHECKPOINT_MODEL_REVISION + 1);
    fs::write(header, serde_json::to_vec(&metadata).unwrap()).unwrap();

    let resumed = fixture.batch("2", "saved");
    assert!(!resumed.status.success(), "{resumed:?}");
    assert!(String::from_utf8_lossy(&resumed.stderr).contains("model revision differs"));
    assert!(resumed.stdout.is_empty());
    assert!(!missing.exists());
}

#[test]
fn rejects_a_case_record_without_the_current_model_revision() {
    let fixture = Fixture::new();
    assert!(fixture.batch("2", "saved").status.success());
    let saved = fixture.0.join("saved");
    let missing = saved.join("case-0.json");
    fs::remove_file(&missing).unwrap();
    let case = saved.join("case-1.json");
    let mut record: Value = serde_json::from_slice(&fs::read(&case).unwrap()).unwrap();

    for revision in [Some(sixdof_cli::CHECKPOINT_MODEL_REVISION + 1), None] {
        match revision {
            Some(revision) => record["model_revision"] = Value::from(revision),
            None => {
                record.as_object_mut().unwrap().remove("model_revision");
            }
        }
        fs::write(&case, serde_json::to_vec(&record).unwrap()).unwrap();

        let resumed = fixture.batch("2", "saved");
        assert!(!resumed.status.success(), "{revision:?}: {resumed:?}");
        assert!(String::from_utf8_lossy(&resumed.stderr).contains("model revision differs"));
        assert!(resumed.stdout.is_empty());
        assert!(!missing.exists());
    }
}

#[test]
fn rejects_malformed_saved_outcomes_before_filling_a_missing_case() {
    let fixture = Fixture::new();
    assert!(fixture.batch("2", "saved").status.success());
    let saved = fixture.0.join("saved");
    let missing = saved.join("case-0.json");
    fs::remove_file(&missing).unwrap();
    let case = saved.join("case-1.json");
    let mut record: Value = serde_json::from_slice(&fs::read(&case).unwrap()).unwrap();

    let mut report: Value = serde_json::from_str(record["report"].as_str().unwrap()).unwrap();

    for outcome in [
        serde_json::json!({"Ok": null}),
        serde_json::json!({"Err": {}}),
    ] {
        report["outcome"] = outcome;
        record["report"] = Value::String(serde_json::to_string(&report).unwrap());
        fs::write(&case, serde_json::to_vec(&record).unwrap()).unwrap();
        let resumed = fixture.batch("2", "saved");
        assert!(!resumed.status.success(), "{resumed:?}");
        assert!(resumed.stdout.is_empty());
        assert!(!missing.exists());
    }
}

#[test]
fn rejects_a_case_from_another_scenario_with_the_same_manifest() {
    let fixture = Fixture::new();
    assert!(fixture.batch("2", "saved").status.success());
    let scenario = fixture.0.join("scenario.toml");
    fs::write(&scenario, SCENARIO.replace("value = 2", "value = 3")).unwrap();
    assert!(fixture.batch("2", "foreign").status.success());
    fs::write(&scenario, SCENARIO).unwrap();

    let missing = fixture.0.join("saved/case-0.json");
    fs::remove_file(&missing).unwrap();
    fs::copy(
        fixture.0.join("foreign/case-1.json"),
        fixture.0.join("saved/case-1.json"),
    )
    .unwrap();

    let resumed = fixture.batch("2", "saved");
    assert!(!resumed.status.success(), "{resumed:?}");
    assert!(resumed.stdout.is_empty());
    assert!(!missing.exists());
}

#[test]
fn rejects_positional_checkpoint_records_before_filling_a_missing_case() {
    let fixture = Fixture::new();
    assert!(fixture.batch("2", "saved").status.success());
    let saved = fixture.0.join("saved");
    let missing = saved.join("case-0.json");
    fs::remove_file(&missing).unwrap();
    let path = saved.join("case-1.json");
    let record: Value = serde_json::from_slice(&fs::read(&path).unwrap()).unwrap();
    let report: Value = serde_json::from_str(record["report"].as_str().unwrap()).unwrap();
    let manifest = &report["manifest"];
    let outcome = &report["outcome"];
    let mut positional_manifest = report.clone();
    positional_manifest["manifest"] =
        serde_json::json!([manifest["index"], manifest["seed"], manifest["duration_ns"]]);
    let ok = &outcome["Ok"];
    let mut positional_state = report.clone();
    positional_state["outcome"]["Ok"] = serde_json::json!([
        ok["tick"],
        ok["time_ns"],
        ok["position_ned"],
        ok["velocity_body"]
    ]);

    let mut invalid = Vec::new();
    invalid.push((
        "envelope",
        serde_json::json!([record["scenario"], record["report"]]),
    ));
    for (label, report) in [
        ("report", serde_json::json!([manifest, outcome])),
        ("manifest", positional_manifest),
        ("state", positional_state),
    ] {
        let mut record = record.clone();
        record["report"] = Value::String(serde_json::to_string(&report).unwrap());
        invalid.push((label, record));
    }
    for (label, record) in invalid {
        fs::write(&path, serde_json::to_vec(&record).unwrap()).unwrap();
        let resumed = fixture.batch("2", "saved");
        assert!(!resumed.status.success(), "{label}: {resumed:?}");
        assert!(resumed.stdout.is_empty());
        assert!(!missing.exists());
    }
}

#[test]
fn rejects_positional_header_cases_before_filling_a_missing_case() {
    let fixture = Fixture::new();
    assert!(fixture.batch("2", "saved").status.success());
    let saved = fixture.0.join("saved");
    let missing = saved.join("case-0.json");
    fs::remove_file(&missing).unwrap();
    let header = saved.join("batch.json");
    let mut metadata: Value = serde_json::from_slice(&fs::read(&header).unwrap()).unwrap();
    for case in metadata["cases"].as_array_mut().unwrap() {
        *case = serde_json::json!([case["index"], case["seed"], case["duration_ns"]]);
    }
    fs::write(header, serde_json::to_vec(&metadata).unwrap()).unwrap();

    let resumed = fixture.batch("2", "saved");
    assert!(!resumed.status.success(), "{resumed:?}");
    assert!(resumed.stdout.is_empty());
    assert!(!missing.exists());
}

#[test]
fn rejects_an_unknown_field_in_a_recorded_case_manifest() {
    let fixture = Fixture::new();
    assert!(fixture.batch("2", "saved").status.success());
    let path = fixture.0.join("saved/case-0.json");
    let mut record: Value = serde_json::from_slice(&fs::read(&path).unwrap()).unwrap();
    let mut report: Value = serde_json::from_str(record["report"].as_str().unwrap()).unwrap();
    report["manifest"]["time_step_ns"] = Value::from(1);
    record["report"] = Value::String(serde_json::to_string(&report).unwrap());
    fs::write(path, serde_json::to_vec(&record).unwrap()).unwrap();

    let resumed = fixture.batch("2", "saved");
    assert!(!resumed.status.success(), "{resumed:?}");
    assert!(resumed.stdout.is_empty());
}

#[test]
fn rejects_an_unknown_field_in_a_header_case_manifest() {
    let fixture = Fixture::new();
    assert!(fixture.batch("2", "saved").status.success());
    let header = fixture.0.join("saved/batch.json");
    let mut metadata: Value = serde_json::from_slice(&fs::read(&header).unwrap()).unwrap();
    metadata["cases"][1]["time_step_ns"] = Value::from(1);
    fs::write(header, serde_json::to_vec(&metadata).unwrap()).unwrap();

    let resumed = fixture.batch("2", "saved");
    assert!(!resumed.status.success(), "{resumed:?}");
    assert!(resumed.stdout.is_empty());
}
