use sixdof_cli::{
    summarize_trials, CaseManifest, CaseReport, MetricField, MetricSummary, RunError, RunFailure,
};

fn manifest(index: u64, seed: u64) -> CaseManifest {
    CaseManifest {
        index,
        seed,
        duration_ns: 200_000_000,
    }
}

fn failure(failure: RunFailure) -> RunError {
    RunError {
        last_completed_tick: 1,
        failure,
    }
}

#[test]
fn a_matrix_without_a_successful_case_has_empty_metrics() {
    let reports = [CaseReport {
        manifest: manifest(0, 7),
        outcome: Err(failure(RunFailure::MissingAck)),
    }];
    let summary = summarize_trials(&reports, &[manifest(1, 7)]).unwrap();
    assert_eq!(summary.trial_count, 2);
    assert_eq!(summary.success_count, 0);
    assert_eq!(summary.failed_count, 1);
    assert_eq!(summary.missing_count, 1);
    assert_eq!(summary.metrics.len(), 8);
    let axes = (0..3).flat_map(|i| [MetricField::PositionNed(i), MetricField::VelocityBody(i)]);
    for field in [MetricField::Tick, MetricField::TimeNs]
        .into_iter()
        .chain(axes)
    {
        let metric = summary.metrics.iter().find(|metric| metric.field == field);
        let empty = MetricSummary {
            field,
            sample_count: 0,
            denominator: 2,
            min: None,
            max: None,
            p50: None,
            p95: None,
        };
        assert_eq!(metric, Some(&empty), "{field:?}");
    }
}
