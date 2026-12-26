use sixdof_cli::{run_batch, CaseManifest, CaseState, Scenario, CHECKPOINT_MODEL_REVISION};

/// Tick, time_ns, then the bits of `position_ned` and `velocity_body`.
type Record = [u64; 8];

/// Results per model revision. Append an entry for a new revision; never edit one.
#[rustfmt::skip]
const REFERENCE: &[(u32, [Record; 3])] = &[(1, [
    [10, 3_000_000_000, 0x3fd3_acf5_13ea_3937, 0, 0x4013_9eb8_51eb_851f,
        0x3fd3_acf5_13ea_3938, 0, 0x4023_9eb8_51eb_851f],
    [10, 3_000_000_000, 0x3fde_eb99_1317_f5b4, 0, 0x4013_9eb8_51eb_851f,
        0x3fde_eb99_1317_f5b4, 0, 0x4023_9eb8_51eb_851f],
    [10, 3_000_000_000, 0xbfe5_c407_3313_6643, 0, 0x4013_9eb8_51eb_851f,
        0xbfe5_c407_3313_6644, 0, 0x4023_9eb8_51eb_851f],
])];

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

#[test]
fn results_change_only_with_a_new_model_revision() {
    let (revision, expected) = REFERENCE.last().unwrap();
    assert_eq!(
        *revision, CHECKPOINT_MODEL_REVISION,
        "append the results of the new model revision to REFERENCE"
    );
    let actual = current_results().map(|state| {
        let [n, e, d] = state.position_ned.map(f64::to_bits);
        let [u, v, w] = state.velocity_body.map(f64::to_bits);
        [state.tick, state.time_ns, n, e, d, u, v, w]
    });
    assert_eq!(
        actual, *expected,
        "results changed: raise CHECKPOINT_MODEL_REVISION and append an entry"
    );
}
