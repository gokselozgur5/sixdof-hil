use sixdof_cli::{run_batch, CaseManifest, Scenario};

const STEP_NS: u64 = 100_000_000;

fn scenario() -> Scenario {
    Scenario::from_toml(
        r#"
seed = 42
start_time = { value = 2, unit = "s" }
time_step = { value = 100, unit = "ms" }
sensors = [{ id = "imu", period = { value = 100, unit = "ms" } }]
"#,
    )
    .unwrap()
}

#[test]
fn batches_use_stable_seeds_and_report_in_index_order() {
    let scenario = scenario();
    let cases = [0, 1, 2].map(|index| CaseManifest::new(scenario.seed, index, 2 * STEP_NS));
    assert_eq!(
        cases.map(|case| case.seed),
        [
            0xa759_ea27_d472_7622,
            0xbdd7_3226_2feb_6e95,
            0x28ef_e333_b266_f103
        ]
    );

    let sorted = run_batch(&scenario, cases);
    let reordered = run_batch(&scenario, [cases[2], cases[0], cases[1]]);
    assert_eq!(reordered, sorted);
    for (report, case) in sorted.iter().zip(cases) {
        assert_eq!(report.manifest, case);
        let state = report.outcome.unwrap();
        assert_eq!((state.tick, state.time_ns), (2, 2_200_000_000));
    }
    assert_ne!(
        sorted[0].outcome.unwrap().position_ned[0],
        sorted[1].outcome.unwrap().position_ned[0]
    );
}
