use sixdof_dynamics::RigidBody6Dof;
use sixdof_env::IsaAtmosphere;
use sixdof_vehicles::{wing_load, WingReference};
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

const REFERENCE: WingReference = WingReference {
    area_m2: 2.0,
    span_m: 4.0,
    chord_m: 0.5,
    offset_b: [1.0, 0.0, 0.0],
};

const ATMOSPHERE: IsaAtmosphere = IsaAtmosphere {
    temperature_k: 300.0,
    pressure_pa: (8314.32 / 28.9644) * 300.0,
};

fn state(vel_b: [f64; 3]) -> RigidBody6Dof {
    RigidBody6Dof {
        pos_ned: [0.0; 3],
        vel_b,
        quat_nb: [1.0, 0.0, 0.0, 0.0],
        omega_b: [0.0; 3],
    }
}

#[test]
fn matches_hand_worked_coefficients_and_loads_under_mirrored_angles() {
    let table = WingTable::new(LIMITS, grid()).unwrap();
    for (a, b) in [(1.0, 1.0), (-1.0, 1.0), (1.0, -1.0), (-1.0, -1.0)] {
        // Both angles have magnitude pi/4. Speed squared is 36 and density is 1.
        let body = state([3.0, b * 18.0_f64.sqrt(), 3.0 * a]);
        let (c, load) = wing_load(&body, [0.0; 3], ATMOSPHERE, &table, REFERENCE).unwrap();
        assert_eq!(load.offset_b, [1.0, 0.0, 0.0]);
        for (actual, expected) in [
            (c.force_b, [-1.0, b, -2.0 * a]),
            (c.moment_b, [3.0 * b, -4.0 * a, 2.5 * a * b]),
            (load.force_b, [-36.0, 36.0 * b, -72.0 * a]),
            (load.torque_b, [432.0 * b, -72.0 * a, 360.0 * a * b]),
        ] {
            for (actual, expected) in actual.into_iter().zip(expected) {
                assert!((actual - expected).abs() < 1e-10, "{actual} vs {expected}");
            }
        }
    }
}
