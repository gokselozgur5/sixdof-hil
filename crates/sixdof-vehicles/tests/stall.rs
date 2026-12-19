use sixdof_vehicles::{StallBlend, WingCoefficients, WingTable};

const INTERVAL: [f64; 2] = [0.25, 0.75];

fn table(scale: f64) -> WingTable {
    let grid = [-1.0, 0.0, 1.0].map(|a| {
        [-1.0, 0.0, 1.0].map(|b| WingCoefficients {
            force_b: [-scale, 2.0 * b * scale, -4.0 * a * scale],
            moment_b: [6.0 * b * scale, -8.0 * a * scale, 10.0 * a * b * scale],
        })
    });
    WingTable::new([1.0, 1.0], grid).unwrap()
}

#[test]
fn selects_exact_endpoints_and_interpolates_signed_coefficients() {
    let pre = table(1.0);
    let post = table(0.5);
    let midpoint = table(0.75);
    let blend = StallBlend::new(pre.clone(), post.clone(), INTERVAL).unwrap();
    for sign in [-1.0, 1.0] {
        for (magnitude, expected) in [
            (0.0, &pre),
            (INTERVAL[0], &pre),
            (0.5, &midpoint),
            (INTERVAL[1], &post),
            (1.0, &post),
        ] {
            let alpha = sign * magnitude;
            assert_eq!(blend.evaluate(alpha, 0.25), expected.evaluate(alpha, 0.25));
        }
    }
}
