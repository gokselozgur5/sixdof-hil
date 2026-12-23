use sixdof_env::DrydenGust;

#[test]
fn gust_moments_match_dryden_at_two_sample_rates() {
    const LAG_NS: u64 = 400_000_000;
    let lengths = [20.0, 30.0, 40.0];
    let sigma = [1.0, 2.0, 0.5];
    let speed = 20.0;

    for (dt_ns, first_seed) in [(20_000_000, 1), (40_000_000, 65)] {
        let lag = (LAG_NS / dt_ns) as usize;
        let samples = (200_000_000_000 / dt_ns) as usize;
        let mut power = [0.0; 3];
        let mut lag_product = [0.0; 3];
        for seed in first_seed..first_seed + 64 {
            let mut gust = DrydenGust::new(dt_ns, speed, lengths, sigma, seed).unwrap();
            // Twenty seconds is ten time constants of the slowest axis.
            for _ in 0..20_000_000_000 / dt_ns {
                gust.step(dt_ns).unwrap();
            }
            let trace: Vec<_> = (0..samples + lag)
                .map(|_| gust.step(dt_ns).unwrap())
                .collect();
            for (now, later) in trace.iter().zip(&trace[lag..]) {
                for axis in 0..3 {
                    power[axis] += now[axis] * now[axis];
                    lag_product[axis] += now[axis] * later[axis];
                }
            }
        }

        for axis in 0..3 {
            // Continuous Dryden autocorrelation, with x = lag / time constant.
            let x = LAG_NS as f64 * 1e-9 * speed / lengths[axis];
            let expected = (-x).exp() * if axis == 0 { 1.0 } else { 1.0 - x / 2.0 };
            let variance_ratio = power[axis] / (64 * samples) as f64 / sigma[axis].powi(2);
            let correlation = lag_product[axis] / power[axis];
            // Allow for sampling error and the finite bilinear step.
            assert!(
                (variance_ratio - 1.0).abs() < 0.07,
                "{dt_ns} ns axis {axis}: {variance_ratio}"
            );
            assert!(
                (correlation - expected).abs() < 0.05,
                "{dt_ns} ns axis {axis}: {correlation} vs {expected}"
            );
        }
    }
}
