const NMAX: usize = 12;

fn schmidt_scale(n: usize, m: usize) -> f64 {
    if m == 0 {
        return 1.0;
    }
    let mut ratio = 2.0;
    for k in (n - m + 1)..=(n + m) {
        ratio /= k as f64;
    }
    ratio.sqrt()
}
/// Schmidt semi-normalized Legendre functions and latitude derivatives.
pub(crate) fn schmidt_legendre(
    sin_lat: f64,
    cos_lat: f64,
) -> ([[f64; NMAX + 1]; NMAX + 1], [[f64; NMAX + 1]; NMAX + 1]) {
    let mut p = [[0.0; NMAX + 1]; NMAX + 1];
    let mut dp = [[0.0; NMAX + 1]; NMAX + 1];
    p[0][0] = 1.0;
    for m in 1..=NMAX {
        let odd = (2 * m - 1) as f64;
        p[m][m] = odd * cos_lat * p[m - 1][m - 1];
        dp[m][m] = odd * (cos_lat * dp[m - 1][m - 1] - sin_lat * p[m - 1][m - 1]);
    }
    for m in 0..NMAX {
        let odd = (2 * m + 1) as f64;
        p[m + 1][m] = odd * sin_lat * p[m][m];
        dp[m + 1][m] = odd * (sin_lat * dp[m][m] + cos_lat * p[m][m]);
    }
    for m in 0..=NMAX {
        for n in (m + 2)..=NMAX {
            let denom = (n - m) as f64;
            p[n][m] = ((2 * n - 1) as f64 * sin_lat * p[n - 1][m]
                - (n + m - 1) as f64 * p[n - 2][m])
                / denom;
            dp[n][m] = ((2 * n - 1) as f64 * (sin_lat * dp[n - 1][m] + cos_lat * p[n - 1][m])
                - (n + m - 1) as f64 * dp[n - 2][m])
                / denom;
        }
    }
    for n in 0..=NMAX {
        for m in 1..=n {
            let scale = schmidt_scale(n, m);
            p[n][m] *= scale;
            dp[n][m] *= scale;
        }
    }
    (p, dp)
}
