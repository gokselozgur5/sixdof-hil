use std::f64::consts::FRAC_1_SQRT_2;

use sixdof_dynamics::{body_to_ned, MassProperties, RigidBody6Dof, SimClock, SimError, Wrench};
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

#[test]
fn gravity_force_drives_free_fall_once() {
    let mass = mass(3.0);
    for quat_nb in [LEVEL, ROLL_90] {
        let mut body = RigidBody6Dof {
            pos_ned: [0.0; 3],
            vel_b: [0.0; 3],
            quat_nb,
            omega_b: [0.0; 3],
        };
        let mut clock = SimClock {
            tick: 0,
            time_ns: 0,
            dt_ns: 10_000_000,
        };
        for _ in 0..100 {
            let wrench = Wrench {
                force_b: uniform_gravity_force(&mass, body.quat_nb).unwrap(),
                torque_b: [0.0; 3],
            };
            body.step(&mut clock, &mass, wrench, [0.0; 3]).unwrap();
        }

        assert_eq!(clock.tick, 100);
        assert_eq!(clock.time_ns, 1_000_000_000);
        let velocity_ned = body_to_ned(body.quat_nb, body.vel_b).unwrap();
        assert_vector_close(velocity_ned, [0.0, 0.0, G]);
        assert_vector_close(body.pos_ned, [0.0, 0.0, 0.5 * G]);
        assert_eq!(body.omega_b, [0.0; 3]);
    }
}

#[test]
fn gravity_force_normalizes_attitude() {
    let force = uniform_gravity_force(&mass(1.0), [2.0, 2.0, 0.0, 0.0]).unwrap();
    assert_vector_close(force, [0.0, G, 0.0]);
}

#[test]
fn gravity_force_rejects_invalid_attitude_and_overflow() {
    let unit_mass = mass(1.0);
    assert_eq!(
        uniform_gravity_force(&unit_mass, [0.0; 4]),
        Err(SimError::QuaternionDegenerate)
    );
    assert_eq!(
        uniform_gravity_force(&unit_mass, [f64::NAN, 0.0, 0.0, 0.0]),
        Err(SimError::NonFiniteState)
    );
    assert_eq!(
        uniform_gravity_force(&mass(f64::MAX), LEVEL),
        Err(SimError::NonFiniteState)
    );
}
