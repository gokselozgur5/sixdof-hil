use crate::field_legendre::schmidt_legendre;
use crate::field_terms::{east_term, timed_coeff};

const NMAX: usize = 12;
const REFERENCE_RADIUS_M: f64 = 6_371_200.0;
const EPOCH_YEAR: f64 = 2025.0;

/// Synthesize geodetic north, east and down field components in nanotesla.
pub(crate) fn synthesize_ned(
    lat_deg: f64,
    lon_deg: f64,
    sin_gc: f64,
    cos_gc: f64,
    radius_m: f64,
    epoch_year: f64,
) -> [f64; 3] {
    let dt = epoch_year - EPOCH_YEAR;
    let (p, dp) = schmidt_legendre(sin_gc, cos_gc);
    let lon = lon_deg.to_radians();
    let mut xp = 0.0;
    let mut yp = 0.0;
    let mut zp = 0.0;
    let mut power = (REFERENCE_RADIUS_M / radius_m).powi(2);
    let radius_ratio = REFERENCE_RADIUS_M / radius_m;
    for n in 1..=NMAX {
        power *= radius_ratio;
        for m in 0..=n {
            let (g, h) = timed_coeff(n, m, dt);
            let (sin_m, cos_m) = (m as f64 * lon).sin_cos();
            let gcs = g * cos_m + h * sin_m;
            xp -= power * gcs * dp[n][m];
            zp -= (n + 1) as f64 * power * gcs * p[n][m];
            yp += east_term(
                m,
                [g, h],
                [sin_m, cos_m],
                [p[n][m], dp[n][m]],
                [sin_gc, cos_gc],
                power,
            );
        }
    }
    let delta = sin_gc.atan2(cos_gc) - lat_deg.to_radians();
    let (sin_d, cos_d) = delta.sin_cos();
    [xp * cos_d - zp * sin_d, yp, xp * sin_d + zp * cos_d]
}
