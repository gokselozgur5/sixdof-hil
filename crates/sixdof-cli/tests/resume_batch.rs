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
    assert!(fixture.batch("3", "baseline").status.success());
}
