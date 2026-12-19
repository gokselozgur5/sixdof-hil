use sixdof_env::{air_density, isa_atmosphere, speed_of_sound, AirPropertiesError, IsaAtmosphere};

#[test]
fn matches_standard_atmosphere_reference_values() {
    // U.S. Standard Atmosphere, 1976. Altitudes are geopotential meters.
    let fixtures = [
        (0.0, 1.225, 340.294),
        (11_000.0, 0.363_918, 295.069),
        (20_000.0, 0.088_034_9, 295.069),
    ];
    for (altitude_m, expected_density, expected_speed) in fixtures {
        let state = isa_atmosphere(altitude_m).unwrap().unwrap();
        let density = air_density(state).unwrap();
        let speed = speed_of_sound(state).unwrap();
        assert!(
            (density - expected_density).abs() < 1e-6,
            "at {altitude_m} m: {density} kg/m^3, expected {expected_density} kg/m^3"
        );
        assert!(
            (speed - expected_speed).abs() < 0.001,
            "at {altitude_m} m: {speed} m/s, expected {expected_speed} m/s"
        );
    }
}

#[test]
fn rejects_nonphysical_atmospheric_states() {
    for invalid in [0.0, -0.0, -1.0, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        let bad_temperature = IsaAtmosphere {
            temperature_k: invalid,
            pressure_pa: 101_325.0,
        };
        let bad_pressure = IsaAtmosphere {
            temperature_k: 288.15,
            pressure_pa: invalid,
        };
        for derive in [air_density as fn(IsaAtmosphere) -> _, speed_of_sound] {
            assert_eq!(
                derive(bad_temperature),
                Err(AirPropertiesError::InvalidTemperature)
            );
            assert_eq!(
                derive(bad_pressure),
                Err(AirPropertiesError::InvalidPressure)
            );
        }
    }
}

#[test]
fn handles_extreme_positive_finite_states() {
    let smallest_positive = f64::from_bits(1);
    for (temperature_k, pressure_pa) in
        [(smallest_positive, f64::MAX), (f64::MAX, smallest_positive)]
    {
        let state = IsaAtmosphere {
            temperature_k,
            pressure_pa,
        };
        assert_eq!(
            air_density(state),
            Err(AirPropertiesError::UnrepresentableOutput)
        );
        let speed = speed_of_sound(state).unwrap();
        assert!(speed.is_finite() && speed > 0.0);
    }

    let both_large = IsaAtmosphere {
        temperature_k: f64::MAX,
        pressure_pa: f64::MAX,
    };
    assert!((air_density(both_large).unwrap() - 0.003_483_68).abs() < 1e-8);
}
