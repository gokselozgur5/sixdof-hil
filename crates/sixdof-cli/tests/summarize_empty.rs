use sixdof_cli::{summarize_trials, MetricField, MetricSummary};

#[test]
fn a_matrix_without_any_case_has_zero_counts_and_empty_metrics() {
    let summary = summarize_trials(&[], &[]).expect("an empty matrix is valid");

    assert_eq!(summary.trial_count, 0);
    assert_eq!(summary.success_count, 0);
    assert_eq!(summary.failed_count, 0);
    assert_eq!(summary.missing_count, 0);
    assert!(summary.by_reason_and_seed.is_empty());
    assert_eq!(summary.metrics.len(), 8);
    for field in [
        MetricField::Tick,
        MetricField::TimeNs,
        MetricField::PositionNed(0),
        MetricField::PositionNed(1),
        MetricField::PositionNed(2),
        MetricField::VelocityBody(0),
        MetricField::VelocityBody(1),
        MetricField::VelocityBody(2),
    ] {
        let expected = MetricSummary {
            field,
            sample_count: 0,
            denominator: 0,
            min: None,
            max: None,
            p50: None,
            p95: None,
        };
        assert!(summary.metrics.contains(&expected), "{field:?}");
    }
}
