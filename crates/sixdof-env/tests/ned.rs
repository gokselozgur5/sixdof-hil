use sixdof_env::{geodetic_to_ecef, LocalNed};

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
