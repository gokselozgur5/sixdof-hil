use sixdof_env::LocalNed;

const SEMI_MAJOR_AXIS_M: f64 = 6_378_137.0;
const FLATTENING: f64 = 1.0 / 298.257_223_563;
const ECCENTRICITY_SQUARED: f64 = FLATTENING * (2.0 - FLATTENING);

fn on_polar_axis(lat_deg: f64) -> bool {
    lat_deg.to_bits() == 90.0_f64.to_bits() || lat_deg.to_bits() == (-90.0_f64).to_bits()
}

fn independent_ecef(lat_deg: f64, lon_deg: f64, height_m: f64) -> [f64; 3] {
    let (sin_lat, cos_lat) = lat_deg.to_radians().sin_cos();
    let (sin_lon, cos_lon) = lon_deg.to_radians().sin_cos();
    let n = SEMI_MAJOR_AXIS_M / (1.0 - ECCENTRICITY_SQUARED * sin_lat * sin_lat).sqrt();
    let radial_m = if on_polar_axis(lat_deg) {
        0.0
    } else {
        (n + height_m) * cos_lat
    };
    [
        radial_m * cos_lon,
        radial_m * sin_lon,
        (n * (1.0 - ECCENTRICITY_SQUARED) + height_m) * sin_lat,
    ]
}

fn orthonormal_ned(lat_deg: f64, lon_deg: f64) -> [[f64; 3]; 3] {
    let (sin_lat, cos_lat) = lat_deg.to_radians().sin_cos();
    let (sin_lon, cos_lon) = lon_deg.to_radians().sin_cos();
    [
        [-sin_lat * cos_lon, -sin_lat * sin_lon, cos_lat],
        [-sin_lon, cos_lon, 0.0],
        [-cos_lat * cos_lon, -cos_lat * sin_lon, -sin_lat],
    ]
}

fn project(origin: [f64; 3], axes: [[f64; 3]; 3], point: [f64; 3]) -> [f64; 3] {
    let delta = [
        point[0] - origin[0],
        point[1] - origin[1],
        point[2] - origin[2],
    ];
    axes.map(|axis| axis[0] * delta[0] + axis[1] * delta[1] + axis[2] * delta[2])
}

const AXIS_LIMIT: f64 = 1e-12;

fn assert_ned(actual: [f64; 3], expected: [f64; 3]) {
    assert!(actual.into_iter().all(f64::is_finite), "{actual:?}");
    for (got, want) in actual.into_iter().zip(expected) {
        assert!(
            (got - want).abs() < AXIS_LIMIT,
            "{actual:?} != {expected:?}"
        );
    }
}

#[test]
fn polar_origins_match_independent_ecef() {
    for origin in [[90.0, 0.0, 0.0], [-90.0, 90.0, 25.0]] {
        let frame = LocalNed::from_geodetic(origin[0], origin[1], origin[2]).unwrap();
        let origin_ecef = independent_ecef(origin[0], origin[1], origin[2]);
        let ned = frame.ecef_to_ned(origin_ecef).unwrap();
        assert_ned(ned, [0.0, 0.0, 0.0]);
        let axes = orthonormal_ned(origin[0], origin[1]);
        for (axis, want) in
            axes.into_iter()
                .zip([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
        {
            let point = [
                origin_ecef[0] + axis[0],
                origin_ecef[1] + axis[1],
                origin_ecef[2] + axis[2],
            ];
            assert_ned(project(origin_ecef, axes, point), want);
            assert_ned(frame.ecef_to_ned(point).unwrap(), want);
        }
    }
}

#[test]
fn neighboring_longitudes_and_near_pole_displacements_match_the_frame() {
    let origins = [
        [90.0, 23.0, 10.0],
        [-90.0, -141.5, -8.0],
        [89.999, 0.0, 0.0],
        [-89.999, 47.5, 12.0],
    ];
    for origin in origins {
        let frame = LocalNed::from_geodetic(origin[0], origin[1], origin[2]).unwrap();
        let origin_ecef = independent_ecef(origin[0], origin[1], origin[2]);
        let axes = orthonormal_ned(origin[0], origin[1]);
        for lon_delta in [0.0, 1.0e-9, 1.0e-6, 0.25] {
            let sample = [origin[0], origin[1] + lon_delta, origin[2] + 0.5];
            let sample_ecef = independent_ecef(sample[0], sample[1], sample[2]);
            let expected = project(origin_ecef, axes, sample_ecef);
            assert_ned(frame.ecef_to_ned(sample_ecef).unwrap(), expected);
        }
    }
}

#[test]
fn reference_meridian_stays_apart_from_physical_pole_displacement() {
    for lat in [90.0, -90.0] {
        let height = 25.0;
        let pole = independent_ecef(lat, 0.0, height);
        let physical = [pole[0] + 1.0, pole[1], pole[2]];
        let mut ranges = [0.0; 3];
        let mut first = [0.0; 3];
        for (index, lon) in [0.0, 90.0, -37.5].into_iter().enumerate() {
            let frame = LocalNed::from_geodetic(lat, lon, height).unwrap();
            let origin_ecef = independent_ecef(lat, lon, height);
            assert_eq!(origin_ecef, pole);
            assert_ned(frame.ecef_to_ned(origin_ecef).unwrap(), [0.0, 0.0, 0.0]);
            let expected = project(origin_ecef, orthonormal_ned(lat, lon), physical);
            let actual = frame.ecef_to_ned(physical).unwrap();
            assert_ned(actual, expected);
            ranges[index] =
                (actual[0] * actual[0] + actual[1] * actual[1] + actual[2] * actual[2]).sqrt();
            assert!(ranges[index].is_finite());
            if index == 0 {
                first = actual;
            } else {
                assert_ne!(actual, first);
            }
        }
        for range in ranges {
            assert!((range - 1.0).abs() < AXIS_LIMIT, "{range}");
        }
    }
}
