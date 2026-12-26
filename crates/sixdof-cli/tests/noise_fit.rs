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

#[test]
fn analytic_table_recovers_slope_and_coefficient() {
    let (slope, coefficient) = fit_power_law(&analytic_table());
    assert!((slope + 0.5).abs() < 1e-9, "slope {slope}");
    assert!((coefficient - 0.01).abs() < 1e-9, "value {coefficient}");
}
