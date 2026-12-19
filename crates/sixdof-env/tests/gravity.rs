use std::f64::consts::FRAC_1_SQRT_2;

use sixdof_dynamics::MassProperties;
use sixdof_env::uniform_gravity_force;

const G: f64 = 9.80665;
const LEVEL: [f64; 4] = [1.0, 0.0, 0.0, 0.0];
const ROLL_90: [f64; 4] = [FRAC_1_SQRT_2, FRAC_1_SQRT_2, 0.0, 0.0];

fn mass(kg: f64) -> MassProperties {
    MassProperties::new(kg, [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]).unwrap()
}

fn assert_vector_close(actual: [f64; 3], expected: [f64; 3]) {
    for (axis, (actual, expected)) in actual.into_iter().zip(expected).enumerate() {
        assert!(
            (actual - expected).abs() < 1e-12,
            "axis {axis}: expected {expected}, got {actual}"
        );
    }
}

#[test]
fn gravity_force_has_expected_direction_and_scales_with_mass() {
    // At positive 90-degree roll, body right aligns with NED down.
    for (attitude, acceleration) in [(LEVEL, [0.0, 0.0, G]), (ROLL_90, [0.0, G, 0.0])] {
        for kg in [1.0, 3.0] {
            let force = uniform_gravity_force(&mass(kg), attitude).unwrap();
            assert_vector_close(force, acceleration.map(|component| kg * component));
        }
    }
}
