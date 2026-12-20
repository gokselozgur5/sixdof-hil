use sixdof_vehicles::{StallBlend, WingCoefficients, WingTable};

const INTERVAL: [f64; 2] = [0.25, 0.75];
const BETA: f64 = 0.25;

fn table(scale: f64) -> WingTable {
    let grid = [-1.0, 0.0, 1.0].map(|a| {
        [-1.0, 0.0, 1.0].map(|b| WingCoefficients {
            force_b: [-scale, 2.0 * b * scale, -4.0 * a * scale],
            moment_b: [6.0 * b * scale, -8.0 * a * scale, 10.0 * a * b * scale],
        })
    });
    WingTable::new([1.0, 1.0], grid).unwrap()
}

fn knot_coefficients(scale: f64, alpha: f64) -> WingCoefficients {
    WingCoefficients {
        force_b: [-scale, 2.0 * BETA * scale, -4.0 * alpha * scale],
        moment_b: [
            6.0 * BETA * scale,
            -8.0 * alpha * scale,
            10.0 * alpha * BETA * scale,
        ],
    }
}

#[test]
fn smooth_fixture_matches_independent_knot_values_at_both_ends() {
    let blend = StallBlend::new(table(1.0), table(1.0), INTERVAL).unwrap();
    for sign in [-1.0, 1.0] {
        for magnitude in INTERVAL {
            let alpha = sign * magnitude;
            let actual = blend.evaluate(alpha, BETA).unwrap();
            assert_eq!(actual, knot_coefficients(1.0, alpha), "alpha {alpha}");
        }
    }
}
