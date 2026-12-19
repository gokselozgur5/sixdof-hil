const FINAL_TIME_NS: u64 = 1_000_000_000;
const TIMESTEPS_NS: [u64; 3] = [250_000_000, 125_000_000, 62_500_000];
const ERROR_FLOOR: f64 = 1e-12;

fn check_order(method: &str, position: impl Fn(u64) -> [f64; 3], expected: f64) {
    // Integrate the NED acceleration [cos(t), sin(t), 0] from rest to one second.
    let reference = [1.0 - 1.0_f64.cos(), 1.0 - 1.0_f64.sin(), 0.0];
    let mut previous: Option<(u64, f64)> = None;
    for dt_ns in TIMESTEPS_NS {
        let [north, east, down] = position(dt_ns);
        let error = (north - reference[0])
            .hypot(east - reference[1])
            .hypot(down);
        eprintln!("{method}: dt={dt_ns} ns, final position error={error:e} m");
        assert!(
            error.is_finite() && error > ERROR_FLOOR,
            "{method}: unusable error {error:e} at dt={dt_ns} ns, position={:?}",
            [north, east, down]
        );
        if let Some((coarse_dt_ns, coarse_error)) = previous {
            let order = (coarse_error / error).log2();
            eprintln!("{method}: dt={coarse_dt_ns} -> {dt_ns} ns, order={order:.4}");
            assert!(
                (order - expected).abs() <= 0.25,
                "{method}: order {order:.4}, expected {expected} at dt={coarse_dt_ns} -> {dt_ns} ns"
            );
        }
        previous = Some((dt_ns, error));
    }
}

#[test]
fn forward_euler_is_first_order() {
    check_order(
        "Forward Euler",
        |dt_ns| {
            let dt = dt_ns as f64 * 1e-9;
            let (mut north, mut east, mut vn, mut ve) = (0.0, 0.0, 0.0, 0.0);
            for tick in 0..FINAL_TIME_NS / dt_ns {
                let t = (tick * dt_ns) as f64 * 1e-9;
                north += dt * vn;
                east += dt * ve;
                vn += dt * t.cos();
                ve += dt * t.sin();
            }
            [north, east, 0.0]
        },
        1.0,
    );
}
