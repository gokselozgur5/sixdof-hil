use crate::field_coeff::WMM2025;

pub(crate) fn timed_coeff(n: usize, m: usize, dt: f64) -> (f64, f64) {
    let index = n * (n + 1) / 2 + m - 1;
    let (_, _, g, h, gd, hd) = WMM2025[index];
    (g + dt * gd, h + dt * hd)
}

pub(crate) fn east_term(
    m: usize,
    g: f64,
    h: f64,
    sin_m: f64,
    cos_m: f64,
    p: f64,
    dp: f64,
    sin_gc: f64,
    cos_gc: f64,
    power: f64,
) -> f64 {
    let gh = g * sin_m - h * cos_m;
    if cos_gc.abs() > 1e-12 {
        power * m as f64 * gh * p / cos_gc
    } else if m == 1 {
        power * gh * (-sin_gc.signum() * dp)
    } else {
        0.0
    }
}
