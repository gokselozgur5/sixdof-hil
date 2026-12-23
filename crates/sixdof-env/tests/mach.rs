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
        assert_eq!(diagnostics.dynamic_pressure_pa, pressure_pa);
        assert_eq!(diagnostics.mach, mach);
    }
}

#[test]
fn diagnostics_use_the_full_airflow_magnitude() {
    let diagnostics = airflow_diagnostics([3.0, -4.0, 0.0], 2.0, 20.0).unwrap();
    assert_eq!(diagnostics.dynamic_pressure_pa, 25.0);
    assert_eq!(diagnostics.mach, 0.25);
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
