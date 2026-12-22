use sixdof_env::{isa_atmosphere, pressure_altitude, AirPropertiesError};

#[test]
fn recovers_heights_on_both_sides_of_each_layer_boundary() {
    // NASA/TM-2005-213659, Table A1. The reference pressures are rounded.
    let boundaries = [
        (11_000.0, 22_632.06),
        (20_000.0, 5474.89),
        (32_000.0, 868.02),
        (47_000.0, 110.91),
        (51_000.0, 66.94),
        (71_000.0, 3.96),
    ];
    for (boundary_m, reference_pa) in boundaries {
        let modeled_pa = isa_atmosphere(boundary_m).unwrap().unwrap().pressure_pa;
        assert_eq!(pressure_altitude(modeled_pa), Ok(Some(boundary_m)));
        let reference_m = pressure_altitude(reference_pa).unwrap().unwrap();
        assert!((reference_m - boundary_m).abs() < 10.0);

        for height_m in [boundary_m - 0.001, boundary_m + 0.001] {
            let pressure_pa = isa_atmosphere(height_m).unwrap().unwrap().pressure_pa;
            let actual_m = pressure_altitude(pressure_pa).unwrap().unwrap();
            assert!(
                (actual_m - height_m).abs() < 1e-6,
                "height {height_m}: {actual_m}"
            );
            assert_eq!(actual_m < boundary_m, height_m < boundary_m);
        }
    }
}

#[test]
fn handles_pressure_limits_and_invalid_inputs() {
    let sea_pa = isa_atmosphere(0.0).unwrap().unwrap().pressure_pa;
    let top_pa = isa_atmosphere(84_852.0).unwrap().unwrap().pressure_pa;
    assert_eq!(pressure_altitude(sea_pa), Ok(Some(0.0)));
    assert_eq!(pressure_altitude(top_pa), Ok(Some(84_852.0)));
    assert_eq!(pressure_altitude(sea_pa.next_up()), Ok(None));
    assert_eq!(pressure_altitude(top_pa.next_down()), Ok(None));
    for pressure_pa in [0.0, -1.0, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        assert_eq!(
            pressure_altitude(pressure_pa),
            Err(AirPropertiesError::InvalidPressure)
        );
    }
}
