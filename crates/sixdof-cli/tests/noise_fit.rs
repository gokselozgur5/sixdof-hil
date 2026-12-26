#![forbid(unsafe_code)]

use sixdof_cli::{evaluate, fit_power_law, FitEvent as Event};

/// Cluster time in seconds and Allan deviation at that time.
type Point = (f64, f64);

/// 0.01 / sqrt(tau) at unequally spaced cluster times.
fn analytic_table() -> Vec<Point> {
    [1.0_f64, 2.0, 5.0, 10.0, 50.0]
        .map(|tau| (tau, 0.01 / tau.sqrt()))
        .to_vec()
}

#[test]
fn analytic_table_recovers_slope_and_coefficient() {
    let (slope, coefficient) = fit_power_law(&analytic_table());
    assert!((slope + 0.5).abs() < 1e-9, "slope {slope}");
    assert!((coefficient - 0.01).abs() < 1e-9, "value {coefficient}");
}

#[test]
fn library_fit_is_least_squares_on_log_log_axes() {
    let (slope, coefficient) = fit_power_law(&[(1.0, 0.01), (4.0, 0.005)]);
    assert!((slope + 0.5).abs() < 1e-9, "slope {slope}");
    assert!((coefficient - 0.01).abs() < 1e-9, "value {coefficient}");
}

#[test]
fn out_of_range_point_is_reported_before_the_verdict() {
    let mut table = analytic_table();
    table.push((100.0, 0.5));
    assert_eq!(evaluate(&table), [Event::Excluded(100.0), Event::Passed]);
}

#[test]
fn wrong_slope_in_range_fails() {
    let table: Vec<Point> = analytic_table()
        .iter()
        .map(|p| (p.0, 0.01 * p.0.sqrt()))
        .collect();
    assert_eq!(evaluate(&table), [Event::Failed]);
}

#[test]
fn too_few_usable_clusters_are_rejected() {
    let mut table = analytic_table()[..2].to_vec();
    table.push((100.0, 0.5));
    let rejected = Event::Rejected {
        usable: 2,
        required: 3,
    };
    assert_eq!(evaluate(&table), [Event::Excluded(100.0), rejected]);
    assert_eq!(evaluate(&analytic_table()[..3]), [Event::Passed]);
}

#[test]
fn equal_cluster_times_have_no_fit() {
    let equal = [(2.1, 0.010), (2.1, 0.011), (2.1, 0.012)];
    for points in [&equal[..], &equal[..1], &[]] {
        let (slope, coefficient) = fit_power_law(points);
        assert!(slope.is_nan(), "slope {slope} for {points:?}");
        assert!(coefficient.is_nan(), "value {coefficient} for {points:?}");
    }
    let (slope, coefficient) = fit_power_law(&[(1.0, 0.01), (4.0, 0.005)]);
    assert!((slope + 0.5).abs() < 1e-9, "slope {slope}");
    assert!((coefficient - 0.01).abs() < 1e-9, "value {coefficient}");
}

#[test]
fn cluster_times_with_equal_logarithms_have_no_fit() {
    let next = f64::from_bits(4.5_f64.to_bits() + 1);
    assert_eq!(4.5_f64.ln(), next.ln());
    let points = [(4.5, 0.010), (4.5, 0.011), (next, 0.012)];
    let (slope, coefficient) = fit_power_law(&points);
    assert!(slope.is_nan(), "slope {slope}");
    assert!(coefficient.is_nan(), "value {coefficient}");
}
