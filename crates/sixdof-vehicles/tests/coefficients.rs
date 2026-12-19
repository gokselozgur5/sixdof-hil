use sixdof_vehicles::{TableError, WingCoefficients, WingTable};
use std::f64::consts::FRAC_PI_2;

const LIMITS: [f64; 2] = [FRAC_PI_2; 2];

fn grid() -> [[WingCoefficients; 3]; 3] {
    // Let a and b be the signed fractions of the attack and sideslip limits.
    [-1.0, 0.0, 1.0].map(|a| {
        [-1.0, 0.0, 1.0].map(|b| WingCoefficients {
            force_b: [-1.0, 2.0 * b, -4.0 * a],
            moment_b: [6.0 * b, -8.0 * a, 10.0 * a * b],
        })
    })
}

#[test]
fn returns_exact_knots_and_rejects_angles_outside_grid() {
    let knots = grid();
    let table = WingTable::new(LIMITS, knots).unwrap();
    let angles = [-FRAC_PI_2, 0.0, FRAC_PI_2];
    for (i, alpha) in angles.into_iter().enumerate() {
        for (j, beta) in angles.into_iter().enumerate() {
            assert_eq!(table.evaluate(alpha, beta), Ok(knots[i][j]));
        }
    }
    for (alpha, beta) in [(2.0, 0.0), (0.0, -2.0), (f64::NAN, 0.0)] {
        assert_eq!(
            table.evaluate(alpha, beta),
            Err(TableError::AngleOutOfRange)
        );
    }
}
