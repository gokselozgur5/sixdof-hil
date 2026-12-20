use sixdof_env::{ecef_to_geodetic, geodetic_to_ecef};

const SEMI_MAJOR_AXIS_M: f64 = 6_378_137.0;
const FLATTENING: f64 = 1.0 / 298.257_223_563;
const ECCENTRICITY_SQUARED: f64 = FLATTENING * (2.0 - FLATTENING);
const CARTESIAN_LIMIT_M: f64 = 1e-4;

fn independent_ecef(lat_deg: f64, lon_deg: f64, height_m: f64) -> [f64; 3] {
    let (sin_lat, cos_lat) = lat_deg.to_radians().sin_cos();
    let (sin_lon, cos_lon) = lon_deg.to_radians().sin_cos();
    let n = SEMI_MAJOR_AXIS_M / (1.0 - ECCENTRICITY_SQUARED * sin_lat * sin_lat).sqrt();
    [
        (n + height_m) * cos_lat * cos_lon,
        (n + height_m) * cos_lat * sin_lon,
        (n * (1.0 - ECCENTRICITY_SQUARED) + height_m) * sin_lat,
    ]
}

fn cartesian_m(a: [f64; 3], b: [f64; 3]) -> f64 {
    let dx = a[0] - b[0];
    let dy = a[1] - b[1];
    let dz = a[2] - b[2];
    (dx * dx + dy * dy + dz * dz).sqrt()
}

fn reconstruct(lat: f64, lon: f64, height: f64) -> ([f64; 3], [f64; 3], [f64; 3]) {
    let reference = independent_ecef(lat, lon, height);
    let crate_ecef = geodetic_to_ecef(lat, lon, height)
        .unwrap_or_else(|error| panic!("forward {lat} {lon} {height}: {error:?}"));
    let recovered = ecef_to_geodetic(crate_ecef)
        .unwrap_or_else(|error| panic!("inverse {lat} {lon} {height}: {error:?}"));
    let reconstructed = independent_ecef(recovered[0], recovered[1], recovered[2]);
    (reference, recovered, reconstructed)
}

#[test]
fn seeded_grid_reconstructs_cartesian_positions() {
    for [lat, lon, height] in [
        [0.0, 0.0, 0.0],
        [90.0, 23.0, 120.0],
        [-89.999, -180.0, -40.0],
    ] {
        let (reference, _, reconstructed) = reconstruct(lat, lon, height);
        let error_m = cartesian_m(reference, reconstructed);
        assert!(
            error_m < CARTESIAN_LIMIT_M,
            "first failing input lat={lat} lon={lon} height={height} error_m={error_m}"
        );
    }
}
