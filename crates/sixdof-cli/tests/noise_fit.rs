#![forbid(unsafe_code)]

/// Cluster time in seconds and Allan deviation at that time.
type Point = (f64, f64);

/// 0.01 / sqrt(tau) at unequally spaced cluster times.
fn analytic_table() -> Vec<Point> {
    [1.0_f64, 2.0, 5.0, 10.0, 50.0]
        .map(|tau| (tau, 0.01 / tau.sqrt()))
        .to_vec()
}

/// Least squares of ln(sigma) on ln(tau): slope and deviation at tau = 1 s.
fn fit_power_law(points: &[Point]) -> (f64, f64) {
    let logs: Vec<Point> = points.iter().map(|p| (p.0.ln(), p.1.ln())).collect();
    let count = logs.len() as f64;
    let mean_x = logs.iter().map(|p| p.0).sum::<f64>() / count;
    let mean_y = logs.iter().map(|p| p.1).sum::<f64>() / count;
    let covariance: f64 = logs.iter().map(|p| (p.0 - mean_x) * (p.1 - mean_y)).sum();
    let variance: f64 = logs.iter().map(|p| (p.0 - mean_x).powi(2)).sum();
    let slope = covariance / variance;
    (slope, (mean_y - slope * mean_x).exp())
}

#[derive(Debug, PartialEq)]
enum Event {
    Excluded(f64),
    Rejected { usable: usize, required: usize },
    Passed,
    Failed,
}

const FIT_RANGE_S: (f64, f64) = (1.0, 50.0);
const MIN_CLUSTERS: usize = 3;
const TOLERANCE: f64 = 1e-9;

/// Logs every point outside the fitting range, then the verdict on the rest.
fn evaluate(table: &[Point]) -> Vec<Event> {
    let (usable, excluded): (Vec<Point>, Vec<Point>) = table
        .iter()
        .partition(|p| (FIT_RANGE_S.0..=FIT_RANGE_S.1).contains(&p.0));
    let mut log: Vec<Event> = excluded.iter().map(|p| Event::Excluded(p.0)).collect();
    if usable.len() < MIN_CLUSTERS {
        log.push(Event::Rejected {
            usable: usable.len(),
            required: MIN_CLUSTERS,
        });
        return log;
    }
    let (slope, coefficient) = fit_power_law(&usable);
    let matches = (slope + 0.5).abs() < TOLERANCE && (coefficient - 0.01).abs() < TOLERANCE;
    log.push(if matches {
        Event::Passed
    } else {
        Event::Failed
    });
    log
}

#[test]
fn analytic_table_recovers_slope_and_coefficient() {
    let (slope, coefficient) = fit_power_law(&analytic_table());
    assert!((slope + 0.5).abs() < 1e-9, "slope {slope}");
    assert!((coefficient - 0.01).abs() < 1e-9, "value {coefficient}");
}

#[test]
fn library_fit_is_least_squares_on_log_log_axes() {
    let (slope, coefficient) = sixdof_cli::fit_power_law(&[(1.0, 0.01), (4.0, 0.005)]);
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
