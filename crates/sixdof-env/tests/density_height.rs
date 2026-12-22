use sixdof_env::{density_altitude, isa_atmosphere, AirPropertiesError, IsaAtmosphere};

#[test]
fn standard_air_matches_its_altitude_and_warmer_air_reads_higher() {
    let standard = isa_atmosphere(3_000.0).unwrap().unwrap();
    let identity = density_altitude(standard).unwrap().unwrap();
    assert!((identity - 3_000.0).abs() < 1e-6);

    let warmer = IsaAtmosphere {
        temperature_k: standard.temperature_k + 20.0,
        ..standard
    };
    let elevated = density_altitude(warmer).unwrap().unwrap();
    assert!(elevated > 3_000.0);
}

#[test]
fn reports_model_limits_and_invalid_air_separately() {
    for altitude in [0.0, 84_852.0] {
        let state = isa_atmosphere(altitude).unwrap().unwrap();
        assert_eq!(density_altitude(state), Ok(Some(altitude)));
    }

    for pressure_scale in [0.5, 2.0] {
        let altitude = if pressure_scale < 1.0 { 84_852.0 } else { 0.0 };
        let boundary = isa_atmosphere(altitude).unwrap().unwrap();
        let outside = IsaAtmosphere {
            pressure_pa: boundary.pressure_pa * pressure_scale,
            ..boundary
        };
        assert_eq!(density_altitude(outside), Ok(None));
    }

    let invalid = IsaAtmosphere {
        temperature_k: f64::NAN,
        pressure_pa: 101_325.0,
    };
    assert_eq!(
        density_altitude(invalid),
        Err(AirPropertiesError::InvalidTemperature)
    );
}
