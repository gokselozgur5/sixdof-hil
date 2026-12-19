use std::f64::consts::FRAC_1_SQRT_2;

use sixdof_dynamics::{RigidBody6Dof, SimClock};
use sixdof_env::{isa_atmosphere, IsaAtmosphere};
use sixdof_vehicles::air_data;

fn state(vel_b: [f64; 3]) -> RigidBody6Dof {
    RigidBody6Dof {
        pos_ned: [0.0; 3],
        vel_b,
        quat_nb: [1.0, 0.0, 0.0, 0.0],
        omega_b: [0.0; 3],
    }
}

fn sea_level() -> IsaAtmosphere {
    isa_atmosphere(0.0).unwrap().unwrap()
}

fn close(actual: f64, expected: f64) {
    assert!((actual - expected).abs() < 1e-12, "{actual} vs {expected}");
}

#[test]
fn symmetric_sideslip_matches_trigonometric_reference() {
    let mut clock = SimClock {
        tick: 0,
        time_ns: 0,
        dt_ns: 1_000_000,
    };
    for sign in [1.0, -1.0] {
        // With a 90-degree yaw, north wind points left in body axes.
        let mut vehicle = state([12.0, sign * 5.0 - 2.0, 9.0]);
        vehicle.quat_nb = [FRAC_1_SQRT_2, 0.0, 0.0, FRAC_1_SQRT_2];
        let sample = air_data(&vehicle, [2.0, 0.0, 0.0], sea_level()).unwrap();
        let expected_speed = 250.0_f64.sqrt();
        for (actual, expected) in sample.velocity_b.into_iter().zip([12.0, sign * 5.0, 9.0]) {
            close(actual, expected);
        }
        close(sample.speed_mps, expected_speed);
        close(sample.alpha_rad, (12.0_f64 / 15.0).acos());
        close(sample.beta_rad, (sign * 5.0 / expected_speed).asin());
        assert!((sample.dynamic_pressure_pa - 0.5 * 1.225 * 250.0).abs() < 1e-3);
        clock.advance().unwrap();
    }
    assert_eq!((clock.tick, clock.time_ns), (2, 2_000_000));
}

#[test]
fn stationary_backward_and_lateral_flow_have_defined_angles() {
    use std::f64::consts::{FRAC_PI_2, PI};

    for (velocity, speed, alpha, beta) in [
        ([0.0; 3], 0.0, 0.0, 0.0),
        ([-10.0, 0.0, -0.0], 10.0, PI, 0.0),
        ([0.0, 10.0, 0.0], 10.0, 0.0, FRAC_PI_2),
        ([0.0, -10.0, 0.0], 10.0, 0.0, -FRAC_PI_2),
        ([-3.0, 0.0, -4.0], 5.0, -(3.0_f64 / -5.0).acos(), 0.0),
    ] {
        let sample = air_data(&state(velocity), [0.0; 3], sea_level()).unwrap();
        close(sample.speed_mps, speed);
        close(sample.alpha_rad, alpha);
        close(sample.beta_rad, beta);
        assert!((sample.dynamic_pressure_pa - 0.5 * 1.225 * speed * speed).abs() < 1e-3);
    }
}

#[test]
fn subnormal_components_preserve_sideslip() {
    let tiny = f64::from_bits(1);
    let sample = air_data(&state([tiny; 3]), [0.0; 3], sea_level()).unwrap();
    close(sample.beta_rad, (1.0_f64 / 3.0_f64.sqrt()).asin());
}

#[test]
fn malformed_atmosphere_is_rejected_even_at_rest() {
    use sixdof_env::AirPropertiesError::{InvalidPressure, InvalidTemperature};
    use sixdof_vehicles::AirDataError;

    for invalid in [0.0, -1.0, f64::NAN, f64::INFINITY] {
        for (atmosphere, error) in [
            (
                IsaAtmosphere {
                    temperature_k: invalid,
                    ..sea_level()
                },
                InvalidTemperature,
            ),
            (
                IsaAtmosphere {
                    pressure_pa: invalid,
                    ..sea_level()
                },
                InvalidPressure,
            ),
        ] {
            assert_eq!(
                air_data(&state([0.0; 3]), [0.0; 3], atmosphere),
                Err(AirDataError::Atmosphere(error))
            );
        }
    }
}

#[test]
fn large_velocities_only_fail_when_an_output_overflows() {
    use sixdof_vehicles::AirDataError;

    for velocity in [[f64::MAX, f64::MAX, 0.0], [1e200, 0.0, 0.0]] {
        assert_eq!(
            air_data(&state(velocity), [0.0; 3], sea_level()),
            Err(AirDataError::Overflow)
        );
    }
    let atmosphere = IsaAtmosphere {
        pressure_pa: 1e-298,
        ..sea_level()
    };
    let data = air_data(&state([1e200, 0.0, 0.0]), [0.0; 3], atmosphere).unwrap();
    close(data.speed_mps / 1e200, 1.0);
    let expected_pressure = 0.5e102 / (287.053_072 * atmosphere.temperature_k);
    assert!((data.dynamic_pressure_pa / expected_pressure - 1.0).abs() < 1e-8);
}
