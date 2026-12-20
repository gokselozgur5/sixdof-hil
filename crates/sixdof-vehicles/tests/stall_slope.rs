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

const STEP: f64 = 1e-6;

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

fn knot_slope(scale: f64) -> WingCoefficients {
    WingCoefficients {
        force_b: [0.0, 0.0, -4.0 * scale],
        moment_b: [0.0, -8.0 * scale, 10.0 * BETA * scale],
    }
}

fn components(c: WingCoefficients) -> impl Iterator<Item = f64> {
    c.force_b.into_iter().chain(c.moment_b)
}

fn one_sided(blend: &StallBlend, alpha: f64, side: f64) -> WingCoefficients {
    let here = blend.evaluate(alpha, BETA).unwrap();
    let there = blend.evaluate(alpha + side * STEP, BETA).unwrap();
    let slope = |a: f64, b: f64| (b - a) / (side * STEP);
    WingCoefficients {
        force_b: std::array::from_fn(|i| slope(here.force_b[i], there.force_b[i])),
        moment_b: std::array::from_fn(|i| slope(here.moment_b[i], there.moment_b[i])),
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

#[test]
fn smooth_fixture_one_sided_slopes_match_at_both_ends() {
    let blend = StallBlend::new(table(1.0), table(1.0), INTERVAL).unwrap();
    let expected = knot_slope(1.0);
    for sign in [-1.0, 1.0] {
        for magnitude in INTERVAL {
            let alpha = sign * magnitude;
            for side in [-1.0, 1.0] {
                let actual = one_sided(&blend, alpha, side);
                for (got, want) in components(actual).zip(components(expected)) {
                    assert!((got - want).abs() < 1e-8, "alpha {alpha} side {side}");
                }
            }
        }
    }
}
