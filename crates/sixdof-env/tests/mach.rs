use sixdof_env::{airflow_diagnostics, relative_air_velocity, AirflowError};

#[test]
fn wind_changes_dynamic_pressure_and_mach_at_fixed_ground_speed() {
    let identity = [1.0, 0.0, 0.0, 0.0];
    for (wind_north, pressure_pa, mach) in [
        (0.0, 100.0, 0.5),
        (-2.0, 144.0, 0.6),
        (2.0, 64.0, 0.4),
        (10.0, 0.0, 0.0),
    ] {
        let airflow =
            relative_air_velocity([10.0, 0.0, 0.0], [wind_north, 0.0, 0.0], identity).unwrap();
        let diagnostics = airflow_diagnostics(airflow, 2.0, 20.0).unwrap();
        assert!((diagnostics.dynamic_pressure_pa - pressure_pa).abs() < 1e-12);
        assert!((diagnostics.mach - mach).abs() < 1e-12);
        if pressure_pa == 0.0 {
            assert_eq!(diagnostics.dynamic_pressure_pa, 0.0);
            assert_eq!(diagnostics.mach, 0.0);
        }
    }
}

#[test]
fn diagnostics_use_the_full_airflow_magnitude() {
    let diagnostics = airflow_diagnostics([3.0, -4.0, 12.0], 1.0, 26.0).unwrap();
    assert!((diagnostics.dynamic_pressure_pa - 84.5).abs() < 1e-12);
    assert!((diagnostics.mach - 0.5).abs() < 1e-12);
}

#[test]
fn invalid_sound_speed_is_rejected_even_at_rest() {
    for sound_speed in [0.0, -1.0, f64::NAN, f64::INFINITY] {
        assert_eq!(
            airflow_diagnostics([0.0; 3], 2.0, sound_speed),
            Err(AirflowError::InvalidSoundSpeed)
        );
    }
}

#[test]
fn mach_preserves_subnormal_airflow_magnitude() {
    let tiny = f64::from_bits(1);
    let diagnostics = airflow_diagnostics([tiny, tiny, 0.0], 1.0, tiny).unwrap();
    assert_eq!(diagnostics.dynamic_pressure_pa, 0.0);
    assert!((diagnostics.mach - std::f64::consts::SQRT_2).abs() < 1e-12);
    let diagnostics = airflow_diagnostics([tiny, tiny, 0.0], 1.0, 2.5).unwrap();
    assert_eq!(diagnostics.mach, tiny);
}

#[test]
fn diagnostics_can_be_finite_when_air_speed_would_overflow() {
    let huge = f64::MAX;
    let density = f64::from_bits(1);
    let diagnostics = airflow_diagnostics([huge, huge, 0.0], density, huge).unwrap();
    let expected_pressure = (density * huge) * huge;
    assert!((diagnostics.dynamic_pressure_pa / expected_pressure - 1.0).abs() < 1e-12);
    assert!((diagnostics.mach - std::f64::consts::SQRT_2).abs() < 1e-12);
}
