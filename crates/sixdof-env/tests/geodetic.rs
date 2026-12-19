use sixdof_env::{ecef_to_geodetic, GeodeticError};

#[test]
fn recovers_wgs84_directions_and_ellipsoidal_heights() {
    // Reference points use the ellipse parameter beta = atan2(b sin(lat),
    // a cos(lat)), then add height along the outward unit normal.
    let fixtures = [
        (
            [
                -5_116_299.040_513_714,
                17.859_252_755_598,
                3_794_943.966_204_619,
            ],
            [36.75, 179.9998, -427.25],
        ),
        (
            [
                -5_385_512.901_181_252,
                -28.198_479_612_672,
                -3_407_986.465_188_53,
            ],
            [-32.5, -179.9997, 1234.5],
        ),
        (
            [
                0.359_074_786_542,
                -1.057_800_210_68,
                6_357_576.814_245_081_5,
            ],
            [89.99999, -71.25, 824.5],
        ),
        (
            [-0.890_718_434_278, 2.048_512_152_759, -6_356_472.314_244_79],
            [-89.99998, 113.5, -280.0],
        ),
    ];

    for (ecef, [lat, lon, height]) in fixtures {
        let actual = ecef_to_geodetic(ecef).unwrap();
        assert!((actual[0] - lat).abs() < 1e-10, "{actual:?}");
        assert!((actual[1] - lon).abs() < 1e-10, "{actual:?}");
        assert!((actual[2] - height).abs() < 1e-6, "{actual:?}");
    }
}

#[test]
fn defines_pole_and_antimeridian_longitudes() {
    let b = 6_356_752.314_245_179;
    for sign in [-1.0, 1.0] {
        let [lat, lon, height] = ecef_to_geodetic([-0.0, 0.0, sign * (b + 25.0)]).unwrap();
        assert!((lat - sign * 90.0).abs() < 1e-12);
        assert_eq!(lon.to_bits(), 0.0_f64.to_bits());
        assert!((height - 25.0).abs() < 1e-6);
    }
    for y in [-0.0, 0.0] {
        assert_eq!(
            ecef_to_geodetic([-6_378_137.0, y, 0.0]),
            Ok([0.0, -180.0, 0.0])
        );
    }
}

#[test]
fn rejects_undefined_and_nonfinite_coordinates() {
    assert_eq!(ecef_to_geodetic([0.0; 3]), Err(GeodeticError::EarthCenter));
    assert_eq!(
        ecef_to_geodetic([0.0, 0.0, 1.0]),
        Err(GeodeticError::DeepInterior)
    );
    for (index, value) in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY]
        .into_iter()
        .enumerate()
    {
        let mut point = [6_378_137.0; 3];
        point[index] = value;
        assert_eq!(ecef_to_geodetic(point), Err(GeodeticError::NonFiniteInput));
    }
}

#[test]
fn scales_large_finite_coordinates_before_computing_height() {
    let [lat, lon, height] = ecef_to_geodetic([f64::MAX / 2.0; 3]).unwrap();
    assert!((lat - 35.264_389_682_754_654).abs() < 1e-12);
    assert!((lon - 45.0).abs() < 1e-12);
    assert!((height / f64::MAX - 0.75_f64.sqrt()).abs() < 1e-15);
    assert_eq!(
        ecef_to_geodetic([f64::MAX; 3]),
        Err(GeodeticError::UnrepresentableOutput)
    );
}
