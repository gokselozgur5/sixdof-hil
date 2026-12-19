use sixdof_cli::{ConfigError, Scenario};

const TOML: &str = r#"
seed = "18446744073709551615"
start_time = { value = 2, unit = "s" }
time_step = { value = 5, unit = "ms" }
sensors = [
    { id = "imu", period = { value = 10, unit = "ms" } },
    { id = "baro", period = { value = 20, unit = "ms" } },
]
"#;

const JSON: &str = r#"{
    "seed": 18446744073709551615,
    "start_time": {"value": 2000, "unit": "ms"},
    "time_step": {"value": 5000, "unit": "us"},
    "sensors": [
        {"id": "imu", "period": {"value": 10000000, "unit": "ns"}},
        {"id": "baro", "period": {"value": 20000, "unit": "us"}}
    ]
}"#;

#[test]
fn both_formats_load_the_same_canonical_scenario() {
    let toml = Scenario::from_toml(TOML).unwrap();
    let json = Scenario::from_json(JSON).unwrap();
    assert_eq!(toml, json);
    assert_eq!(toml.seed, u64::MAX);
    assert_eq!(toml.clock.tick, 0);
    assert_eq!(toml.clock.time_ns, 2_000_000_000);
    assert_eq!(toml.clock.dt_ns, 5_000_000);
    assert_eq!(toml.sensors.len(), 2);
    assert_eq!(toml.sensors[0].id, "imu");
    assert_eq!(toml.sensors[0].period_ns.get(), 10_000_000);
    assert_eq!(toml.sensors[1].id, "baro");
    assert_eq!(toml.sensors[1].period_ns.get(), 20_000_000);
}

fn reject_in_both_formats(toml: &str, json: &str, expected: impl Fn(&ConfigError) -> bool) {
    for result in [Scenario::from_toml(toml), Scenario::from_json(json)] {
        let err = result.unwrap_err();
        assert!(expected(&err), "unexpected error: {err}");
    }
}

#[test]
fn rejects_duplicate_identifiers_and_invalid_periods() {
    reject_in_both_formats(
        &TOML.replace("baro", "imu"),
        &JSON.replace("baro", "imu"),
        |err| matches!(err, ConfigError::DuplicateSensor(id) if id == "imu"),
    );
    reject_in_both_formats(
        &TOML.replace("value = 10,", "value = 0,"),
        &JSON.replace("10000000", "0"),
        |err| matches!(err, ConfigError::ZeroSensorPeriod(id) if id == "imu"),
    );
}
