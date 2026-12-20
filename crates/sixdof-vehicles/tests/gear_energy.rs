const MASS_KG: f64 = 2.0;
const GRAVITY_M_S2: f64 = 10.0;
const STIFFNESS_N_PER_M: f64 = 800.0;
const DROP_M: f64 = 0.2;

fn independent_max_compression_m() -> f64 {
    let weight_n = MASS_KG * GRAVITY_M_S2;
    let disc = weight_n * weight_n + 2.0 * STIFFNESS_N_PER_M * MASS_KG * GRAVITY_M_S2 * DROP_M;
    (weight_n + disc.sqrt()) / STIFFNESS_N_PER_M
}

#[test]
fn independent_compression_balances_drop_energy() {
    let compression_m = independent_max_compression_m();
    let spring_j = 0.5 * STIFFNESS_N_PER_M * compression_m * compression_m;
    let gravity_j = MASS_KG * GRAVITY_M_S2 * (DROP_M + compression_m);
    assert!(compression_m > 0.0);
    assert!((spring_j - gravity_j).abs() < 1e-12);
}
