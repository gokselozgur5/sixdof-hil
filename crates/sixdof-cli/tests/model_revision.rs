use sixdof_cli::{run_batch, CaseManifest, CaseState, Scenario};

/// Runs cases 0..=2 of the `tests/sweep.rs` scenario for one second each.
fn current_results() -> [CaseState; 3] {
    let scenario = Scenario::from_toml(
        r#"
seed = 42
start_time = { value = 2, unit = "s" }
time_step = { value = 100, unit = "ms" }
sensors = [{ id = "imu", period = { value = 100, unit = "ms" } }]
"#,
    )
    .unwrap();
    let cases = [0, 1, 2].map(|index| CaseManifest::new(scenario.seed, index, 1_000_000_000));
    let reports = run_batch(&scenario, cases);
    std::array::from_fn(|case| reports[case].outcome.unwrap())
}

/// Guards the recording: a broken model must not become the reference.
#[test]
fn results_match_the_closed_form() {
    let forward_speeds = [0.30743147797410897, 0.4831297575436466, -0.6801792142461598];
    for (state, v0) in current_results().into_iter().zip(forward_speeds) {
        assert_eq!((state.tick, state.time_ns), (10, 3_000_000_000));
        let actual = state.position_ned.into_iter().chain(state.velocity_body);
        for (actual, expected) in actual.zip([v0, 0.0, 4.905, v0, 0.0, 9.81]) {
            assert!((actual - expected).abs() <= 1e-12, "{actual} != {expected}");
        }
    }
}
