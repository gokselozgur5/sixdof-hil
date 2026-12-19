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

#[test]
fn rejects_invalid_schema_in_both_formats() {
    for (toml, json) in [
        (
            TOML.replace("seed = \"18446744073709551615\"\n", ""),
            JSON.replace("\"seed\": 18446744073709551615,", ""),
        ),
        (
            TOML.replace(r#""ms""#, r#""m""#),
            JSON.replace(r#""us""#, r#""m""#),
        ),
        (
            TOML.replace("seed =", "unknown ="),
            JSON.replace(r#""seed""#, r#""unknown""#),
        ),
        (
            TOML.replace("value = 5,", "value = nan,"),
            JSON.replace("5000", "1e999"),
        ),
        (
            TOML.replace("value = 5,", "value = 0.5,"),
            JSON.replace("5000", "0.5"),
        ),
        (
            TOML.replace("value = 5,", "extra = 1, value = 5,"),
            JSON.replace("5000", r#"5000, "extra": 1"#),
        ),
        (
            TOML.replace("value = 5,", "value = 5, value = 5,"),
            JSON.replace("5000", r#"5000, "value": 5000"#),
        ),
    ] {
        assert!(matches!(
            Scenario::from_toml(&toml),
            Err(ConfigError::Toml(_))
        ));
        assert!(matches!(
            Scenario::from_json(&json),
            Err(ConfigError::Json(_))
        ));
    }
}

#[test]
fn rejects_zero_steps_and_clock_overflow() {
    reject_in_both_formats(
        &TOML.replace("value = 5,", "value = 0,"),
        &JSON.replace("5000", "0"),
        |err| matches!(err, ConfigError::ZeroTimeStep),
    );
    reject_in_both_formats(
        &TOML.replace("value = 5,", "value = 9223372036854775807,"),
        &JSON.replace("5000", "9223372036854775807"),
        |err| matches!(err, ConfigError::TimeOverflow),
    );
    reject_in_both_formats(
        &TOML
            .replace("value = 2,", "value = 18446744073,")
            .replace("value = 5,", "value = 800,"),
        &JSON
            .replace(r#"2000, "unit": "ms""#, r#"18446744073, "unit": "s""#)
            .replace("5000", "800000"),
        |err| matches!(err, ConfigError::TimeOverflow),
    );
}

#[test]
fn rejects_positional_json_records() {
    for json in [
        r#"[1, {"value":0,"unit":"ns"}, {"value":1,"unit":"ms"}, [{"id":"imu","period":{"value":1,"unit":"ms"}}]]"#.to_owned(),
        JSON.replace(r#"{"value": 5000, "unit": "us"}"#, r#"[5000, "us"]"#),
        JSON.replace(
            r#"{"id": "imu", "period": {"value": 10000000, "unit": "ns"}}"#,
            r#"["imu", {"value": 10000000, "unit": "ns"}]"#,
        ),
    ] {
        assert!(matches!(Scenario::from_json(&json), Err(ConfigError::Json(_))));
    }
}
