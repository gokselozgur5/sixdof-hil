use sixdof_cli::{compare_trials, CaseManifest, CaseReport, CaseState, MetricDelta, MetricField};

fn report(index: u64, seed: u64, north: f64, down: f64) -> CaseReport {
    CaseReport {
        manifest: CaseManifest {
            index,
            seed,
            duration_ns: 200_000_000,
        },
        outcome: Ok(CaseState {
            tick: 2,
            time_ns: 200_000_000,
            position_ned: [north, 0.0, 0.0],
            velocity_body: [0.0, 0.0, down],
        }),
    }
}

#[test]
fn a_difference_out_of_range_is_an_infinite_delta() {
    let baseline = [report(0, 11, -1.0e308, 0.0), report(1, 22, 0.0, 1.0e308)];
    let candidate = [report(0, 11, 1.0e308, 0.0), report(1, 22, 0.0, -1.0e308)];
    let comparison = compare_trials(&baseline, &candidate).unwrap();
    assert_eq!(
        comparison.metric_deltas,
        [
            MetricDelta {
                index: 0,
                field: MetricField::PositionNed(0),
                baseline: -1.0e308,
                candidate: 1.0e308,
                delta: f64::INFINITY,
            },
            MetricDelta {
                index: 1,
                field: MetricField::VelocityBody(2),
                baseline: 1.0e308,
                candidate: -1.0e308,
                delta: f64::NEG_INFINITY,
            },
        ]
    );
    assert!(comparison.outcome_changes.is_empty());
    assert!(comparison.omitted.is_empty());
    assert!(comparison.seed_mismatches.is_empty());
}
