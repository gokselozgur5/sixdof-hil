#![forbid(unsafe_code)]

use std::{env, error::Error, fs, process};

const SCENARIO: &str = r#"{"seed":42,"start_time":{"value":2,"unit":"s"},"time_step":{"value":100,"unit":"ms"},"sensors":[{"id":"imu","period":{"value":100,"unit":"ms"}}]}"#;

#[test]
fn replay_refuses_a_positional_manifest() -> Result<(), Box<dyn Error>> {
    let directory = env::temp_dir().join(format!("sixdof-replay-manifest-{}", process::id()));
    fs::create_dir_all(&directory)?;
    let scenario = directory.join("s.json");
    let manifest = directory.join("m.json");
    fs::write(&scenario, SCENARIO)?;
    let replay = |content: &str| {
        fs::write(&manifest, content)?;
        process::Command::new(env!("CARGO_BIN_EXE_sixdof-cli"))
            .arg("replay")
            .args([&scenario, &manifest])
            .output()
    };
    let positional = replay("[0,42,100000000]")?;
    let named = replay("  {\"index\":0,\"seed\":42,\"duration_ns\":100000000}")?;
    fs::remove_dir_all(&directory)?;

    assert!(!positional.status.success());
    assert!(positional.stdout.is_empty());
    let error = String::from_utf8(positional.stderr)?;
    assert!(error.contains("replay manifest must be a JSON object with named fields"));
    assert!(named.status.success());
    Ok(())
}

#[test]
fn replay_refuses_an_unknown_manifest_field() -> Result<(), Box<dyn Error>> {
    let directory = env::temp_dir().join(format!("sixdof-replay-unknown-{}", process::id()));
    fs::create_dir_all(&directory)?;
    let scenario = directory.join("s.json");
    let manifest = directory.join("m.json");
    fs::write(&scenario, SCENARIO)?;
    fs::write(
        &manifest,
        r#"{"index":0,"seed":42,"duration_ns":100000000,"time_step_ns":1}"#,
    )?;
    let output = process::Command::new(env!("CARGO_BIN_EXE_sixdof-cli"))
        .arg("replay")
        .args([&scenario, &manifest])
        .output()?;
    fs::remove_dir_all(&directory)?;

    assert!(!output.status.success());
    assert!(output.stdout.is_empty());
    let error = String::from_utf8(output.stderr)?;
    assert!(error.contains("unknown field"));
    assert!(error.contains("time_step_ns"));
    Ok(())
}
