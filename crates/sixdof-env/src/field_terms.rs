use crate::field_coeff::WMM2025;

pub(crate) fn timed_coeff(n: usize, m: usize, dt: f64) -> (f64, f64) {
    let index = n * (n + 1) / 2 + m - 1;
    let (_, _, g, h, gd, hd) = WMM2025[index];
    (g + dt * gd, h + dt * hd)
}

pub(crate) fn east_term(
    m: usize,
    coeff: [f64; 2],
    trig: [f64; 2],
    legendre: [f64; 2],
    geocentric: [f64; 2],
    power: f64,
) -> f64 {
    let [g, h] = coeff;
    let [sin_m, cos_m] = trig;
    let [p, dp] = legendre;
    let [sin_gc, cos_gc] = geocentric;
    let gh = g * sin_m - h * cos_m;
    if cos_gc.abs() > 1e-12 {
        power * m as f64 * gh * p / cos_gc
    } else if m == 1 {
        power * gh * (-sin_gc.signum() * dp)
    } else {
        0.0
    }
}
