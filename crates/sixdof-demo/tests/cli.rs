use sixdof_demo::export::render_html;

#[test]
fn recording_text_cannot_end_its_script_element() {
    let template = include_str!("../assets/viewer.html");
    let page = render_html(r#"{"scenario":"</script><b>"}"#);
    let closers = |text: &str| text.matches("</script>").count();
    assert_eq!(closers(&page), closers(template));
    assert!(page.contains(r"\u003c/script>"));
    assert!(!page.contains("__SIXDOF_RECORDING__"));
}

fn run(scenario: &str, out: &str) -> (std::path::PathBuf, std::process::Output) {
    let dir = std::path::Path::new(env!("CARGO_TARGET_TMPDIR")).join(out);
    let _ = std::fs::remove_dir_all(&dir);
    let mut binary = std::process::Command::new(env!("CARGO_BIN_EXE_sixdof-demo"));
    let output = binary.arg(scenario).arg(&dir).output().unwrap();
    (dir, output)
}

#[test]
fn shipped_scenario_gives_the_same_three_files_every_run() {
    let root = env!("CARGO_MANIFEST_DIR");
    let shipped = format!("{root}/../../scenarios/crosswind_gnss_denied.toml");
    let ((a, first), (b, second)) = (run(&shipped, "a"), run(&shipped, "b"));
    assert!(first.status.success() && second.status.success());
    let [page, json, csv] = ["html", "json", "gnss.csv"].map(|extension| {
        let name = format!("crosswind-gnss-denied.{extension}");
        let text = std::fs::read_to_string(a.join(&name)).unwrap();
        assert_eq!(text, std::fs::read_to_string(b.join(&name)).unwrap());
        text
    });
    let value = |text: &str| serde_json::from_str::<serde_json::Value>(text).unwrap();
    let (_, data) = page.split_once(r#"type="application/json">"#).unwrap();
    let recording = value(&json);
    assert_eq!(value(data.split_once("</script>").unwrap().0), recording);
    assert_eq!(recording["end_reason"], "ground");
    let rows = recording["gnss"].as_array().unwrap();
    let at = |t_ns: u64| rows.iter().find(|row| row["t_ns"] == t_ns).unwrap();
    assert_eq!(at(45_000_000_000)["status"], "fresh");
    let north = at(60_200_000_000)["offset_ned"][0].as_f64().unwrap();
    assert!((north - 0.8).abs() < 1e-9);
    assert_eq!(csv.lines().count(), rows.len() + 1);
    let gap = csv.lines().find(|line| line.starts_with("30000000000,"));
    assert!(gap.unwrap().contains(",none,") && gap.unwrap().contains(",,,,"));
}

#[test]
fn missing_scenario_fails_and_writes_nothing() {
    let (dir, output) = run("no-such-scenario.toml", "missing");
    assert!(!output.status.success() && !output.stderr.is_empty());
    assert!(!dir.exists());
}
