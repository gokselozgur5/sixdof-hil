use sixdof_cli::Scenario;

const TOML: &str = r#"
seed = "7"
start_time = { value = 0, unit = "s" }
time_step = { value = 5, unit = "ms" }
sensors = [
    { id = "a|é", period = { value = 1, unit = "ms" } },
    { id = "b", period = { value = 1, unit = "ms" } },
]
"#;

const JSON: &str = r#"{
    "sensors": [
        {"period": {"unit": "us", "value": 1000}, "id": "a|é"},
        {"id": "b", "period": {"value": 1000, "unit": "us"}}
    ],
    "time_step": {"unit": "ns", "value": 5000000},
    "start_time": {"unit": "ms", "value": 0},
    "seed": 7
}"#;

#[test]
fn identity_matches_across_formats_key_order_and_time_units() {
    let toml = Scenario::from_toml(TOML).unwrap();
    let json = Scenario::from_json(JSON).unwrap();
    assert_eq!(toml.canonical_identity(), json.canonical_identity());
}

#[test]
fn identity_changes_with_time_step_or_distinct_sensor_boundaries() {
    let initial = Scenario::from_json(JSON).unwrap();
    let changed_step = Scenario::from_json(&JSON.replace("5000000", "6000000")).unwrap();
    let changed_ids = TOML
        .replace(r#"id = "a|é""#, r#"id = "a""#)
        .replace(r#"id = "b""#, r#"id = "|éb""#);
    let changed_ids = Scenario::from_toml(&changed_ids).unwrap();

    assert_ne!(
        initial.canonical_identity(),
        changed_step.canonical_identity()
    );
    assert_ne!(
        initial.canonical_identity(),
        changed_ids.canonical_identity()
    );
}
