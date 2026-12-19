use sixdof_env::ecef_to_geodetic;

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
