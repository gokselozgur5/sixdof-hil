//! Power-law fit of Allan deviation against cluster time.

/// Least squares of ln(sigma) on ln(tau) over `(tau_s, sigma)` points.
///
/// Returns the slope and the deviation at tau = 1 s. Both values must be
/// positive; fewer than two distinct cluster times give a NaN result.
pub fn fit_power_law(points: &[(f64, f64)]) -> (f64, f64) {
    let logs: Vec<(f64, f64)> = points.iter().map(|p| (p.0.ln(), p.1.ln())).collect();
    let count = logs.len() as f64;
    let mean_x = logs.iter().map(|p| p.0).sum::<f64>() / count;
    let mean_y = logs.iter().map(|p| p.1).sum::<f64>() / count;
    let covariance: f64 = logs.iter().map(|p| (p.0 - mean_x) * (p.1 - mean_y)).sum();
    let variance: f64 = logs.iter().map(|p| (p.0 - mean_x).powi(2)).sum();
    let slope = covariance / variance;
    (slope, (mean_y - slope * mean_x).exp())
}
