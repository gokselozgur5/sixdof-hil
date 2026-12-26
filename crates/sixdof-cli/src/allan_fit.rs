//! Power-law fit of Allan deviation against cluster time.

/// Cluster time in seconds and Allan deviation at that time.
type Point = (f64, f64);

/// Least squares of ln(sigma) on ln(tau) over `(tau_s, sigma)` points.
///
/// Returns the slope and the deviation at tau = 1 s. Both values must be
/// positive; cluster times whose logarithms are all equal, including fewer
/// than two points, give a NaN result.
pub fn fit_power_law(points: &[(f64, f64)]) -> (f64, f64) {
    let logs: Vec<(f64, f64)> = points.iter().map(|p| (p.0.ln(), p.1.ln())).collect();
    // Exact comparison: a rounded mean can leave a tiny nonzero variance.
    if logs.iter().all(|p| p.0 == logs[0].0) {
        return (f64::NAN, f64::NAN);
    }
    let count = logs.len() as f64;
    let mean_x = logs.iter().map(|p| p.0).sum::<f64>() / count;
    let mean_y = logs.iter().map(|p| p.1).sum::<f64>() / count;
    let covariance: f64 = logs.iter().map(|p| (p.0 - mean_x) * (p.1 - mean_y)).sum();
    let variance: f64 = logs.iter().map(|p| (p.0 - mean_x).powi(2)).sum();
    let slope = covariance / variance;
    (slope, (mean_y - slope * mean_x).exp())
}

/// One entry of the log written by [`evaluate`].
#[derive(Debug, PartialEq)]
pub enum FitEvent {
    /// Cluster time outside [`FIT_RANGE_S`].
    Excluded(f64),
    /// Too few points in range to fit.
    Rejected { usable: usize, required: usize },
    /// The fit matches the expected power law.
    Passed,
    /// The fit does not match.
    Failed,
}

/// Inclusive cluster time range in seconds used by [`evaluate`].
pub const FIT_RANGE_S: (f64, f64) = (1.0, 50.0);
/// Fewest in-range points that [`evaluate`] will fit.
pub const MIN_CLUSTERS: usize = 3;
const TOLERANCE: f64 = 1e-9;

/// Logs every point outside the fitting range, then the verdict on the rest.
///
/// The expected law is white noise, `sigma = 0.01 / sqrt(tau)`.
pub fn evaluate(table: &[(f64, f64)]) -> Vec<FitEvent> {
    let (usable, excluded): (Vec<Point>, Vec<Point>) = table
        .iter()
        .partition(|p| (FIT_RANGE_S.0..=FIT_RANGE_S.1).contains(&p.0));
    let mut log: Vec<FitEvent> = excluded.iter().map(|p| FitEvent::Excluded(p.0)).collect();
    if usable.len() < MIN_CLUSTERS {
        log.push(FitEvent::Rejected {
            usable: usable.len(),
            required: MIN_CLUSTERS,
        });
        return log;
    }
    let (slope, coefficient) = fit_power_law(&usable);
    let matches = (slope + 0.5).abs() < TOLERANCE && (coefficient - 0.01).abs() < TOLERANCE;
    log.push(if matches {
        FitEvent::Passed
    } else {
        FitEvent::Failed
    });
    log
}
