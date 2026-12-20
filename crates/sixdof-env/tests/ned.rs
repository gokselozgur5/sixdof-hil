use sixdof_env::{ecef_to_geodetic, geodetic_to_ecef, LocalNed};

fn ned_axes(lat_deg: f64, lon_deg: f64) -> ([f64; 3], [f64; 3], [f64; 3]) {
    let (sin_lat, cos_lat) = lat_deg.to_radians().sin_cos();
    let (sin_lon, cos_lon) = lon_deg.to_radians().sin_cos();
    let north = [-sin_lat * cos_lon, -sin_lat * sin_lon, cos_lat];
    let east = [-sin_lon, cos_lon, 0.0];
    let down = [-cos_lat * cos_lon, -cos_lat * sin_lon, -sin_lat];
    (north, east, down)
}

fn offset(origin: [f64; 3], axis: [f64; 3]) -> [f64; 3] {
    [
        origin[0] + axis[0],
        origin[1] + axis[1],
        origin[2] + axis[2],
    ]
}

#[test]
fn unit_east_north_and_down_match_a_known_origin() {
    let origin = [0.0, 0.0, 0.0];
    let frame = LocalNed::from_geodetic(origin[0], origin[1], origin[2]).unwrap();
    let origin_ecef = geodetic_to_ecef(origin[0], origin[1], origin[2]).unwrap();
    let (north, east, down) = ned_axes(origin[0], origin[1]);

    assert_eq!(frame.ecef_to_ned(origin_ecef).unwrap(), [0.0, 0.0, 0.0]);
    for (axis, expected) in [
        (north, [1.0, 0.0, 0.0]),
        (east, [0.0, 1.0, 0.0]),
        (down, [0.0, 0.0, 1.0]),
    ] {
        let ned = frame.ecef_to_ned(offset(origin_ecef, axis)).unwrap();
        for (actual, want) in ned.into_iter().zip(expected) {
            assert!((actual - want).abs() < 1e-12, "{ned:?} != {expected:?}");
        }
    }
}

#[test]
fn polar_samples_round_trip_with_one_fixed_reference() {
    for origin in [[89.7, 23.0, 120.0], [-89.6, -141.5, -40.0]] {
        let frame = LocalNed::from_geodetic(origin[0], origin[1], origin[2]).unwrap();
        let samples = [
            origin,
            [
                origin[0] + 0.05_f64.copysign(origin[0]),
                origin[1] + 1.25,
                origin[2] + 8.0,
            ],
            [
                origin[0] - 0.02_f64.copysign(origin[0]),
                origin[1] - 2.5,
                origin[2] - 3.5,
            ],
        ];
        for sample in samples {
            let ecef = geodetic_to_ecef(sample[0], sample[1], sample[2]).unwrap();
            let ned = frame.ecef_to_ned(ecef).unwrap();
            if sample != origin {
                let range_m = ned.into_iter().map(|c| c * c).sum::<f64>().sqrt();
                assert!(range_m > 1_000.0, "{ned:?}");
            }
            let recovered = frame.ned_to_ecef(ned).unwrap();
            for (actual, want) in recovered.into_iter().zip(ecef) {
                assert!((actual - want).abs() < 1e-8, "{recovered:?} != {ecef:?}");
            }
            let geodetic = ecef_to_geodetic(recovered).unwrap();
            assert!((geodetic[0] - sample[0]).abs() < 1e-10, "{geodetic:?}");
            assert!((geodetic[1] - sample[1]).abs() < 1e-10, "{geodetic:?}");
            assert!((geodetic[2] - sample[2]).abs() < 1e-6, "{geodetic:?}");
        }
    }
}
