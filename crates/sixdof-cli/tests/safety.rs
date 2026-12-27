#![forbid(unsafe_code)]

use std::{fs, path::Path};

use sixdof_cli::{ConfigError, Scenario};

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
