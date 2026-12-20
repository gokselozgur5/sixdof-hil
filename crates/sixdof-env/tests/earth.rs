use sixdof_env::{ecef_to_geodetic, geodetic_to_ecef};

const SEMI_MAJOR_AXIS_M: f64 = 6_378_137.0;
const FLATTENING: f64 = 1.0 / 298.257_223_563;
const ECCENTRICITY_SQUARED: f64 = FLATTENING * (2.0 - FLATTENING);
const CARTESIAN_LIMIT_M: f64 = 1e-4;
const SEED: u64 = 61;

fn unit_interval(state: &mut u64) -> f64 {
    *state = state.wrapping_add(0x9e37_79b9_7f4a_7c15);
    let mut word = *state;
    word = (word ^ (word >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
    word = (word ^ (word >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
    ((word ^ (word >> 31)) >> 11) as f64 / ((1_u64 << 53) as f64)
}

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

fn require_reconstruction(lat: f64, lon: f64, height: f64, worst: &mut (f64, f64, f64, f64)) {
    let (reference, _, reconstructed) = reconstruct(lat, lon, height);
    let error_m = cartesian_m(reference, reconstructed);
    if error_m > worst.0 {
        *worst = (error_m, lat, lon, height);
    }
    assert!(
        error_m < CARTESIAN_LIMIT_M,
        "first failing input lat={lat} lon={lon} height={height} error_m={error_m}"
    );
}

#[test]
fn seeded_grid_reconstructs_cartesian_positions() {
    let mut worst = (0.0, 0.0, 0.0, 0.0);
    let latitudes = [-90.0, -89.999, -89.7, -45.0, 0.0, 45.0, 89.7, 89.999, 90.0];
    let longitudes = [-180.0, -90.0, 0.0, 90.0, 179.999];
    let heights = [-500.0, 0.0, 1_000.0, 20_000.0];
    for lat in latitudes {
        for lon in longitudes {
            for height in heights {
                require_reconstruction(lat, lon, height, &mut worst);
            }
        }
    }
    let mut state = SEED;
    for _ in 0..256 {
        let lat = unit_interval(&mut state) * 180.0 - 90.0;
        let lon = unit_interval(&mut state) * 360.0 - 180.0;
        let height = unit_interval(&mut state) * 21_000.0 - 1_000.0;
        require_reconstruction(lat, lon, height, &mut worst);
    }
    assert!(
        worst.0 < CARTESIAN_LIMIT_M,
        "worst point lat={} lon={} height={} error_m={}",
        worst.1,
        worst.2,
        worst.3,
        worst.0
    );
}

fn longitude_delta_deg(a: f64, b: f64) -> f64 {
    ((a - b + 180.0).rem_euclid(360.0) - 180.0).abs()
}

#[test]
fn polar_direction_ambiguity_is_not_physical_distance() {
    let mut worst_distance = (0.0, 0.0, 0.0, 0.0);
    let mut worst_direction_deg: f64 = 0.0;
    let mut state = SEED ^ 0x51;
    for lat in [-90.0, -89.999, 89.999, 90.0] {
        for lon in [-180.0, -90.0, 0.0, 23.0, 90.0, 179.999] {
            let height = unit_interval(&mut state) * 2_000.0 - 500.0;
            let (reference, recovered, reconstructed) = reconstruct(lat, lon, height);
            let error_m = cartesian_m(reference, reconstructed);
            if error_m > worst_distance.0 {
                worst_distance = (error_m, lat, lon, height);
            }
            assert!(
                error_m < CARTESIAN_LIMIT_M,
                "first failing input lat={lat} lon={lon} height={height} error_m={error_m}"
            );
            let radial_m = reconstructed[0].hypot(reconstructed[1]);
            let direction_deg = longitude_delta_deg(recovered[1], lon);
            let on_axis =
                lat.to_bits() == 90.0_f64.to_bits() || lat.to_bits() == (-90.0_f64).to_bits();
            if on_axis {
                worst_direction_deg = worst_direction_deg.max(direction_deg);
                assert!(radial_m < CARTESIAN_LIMIT_M, "pole radial_m={radial_m}");
            } else {
                assert!(
                    direction_deg < 1e-6,
                    "off-pole direction lat={lat} lon={lon} delta_deg={direction_deg}"
                );
            }
        }
    }
    assert!(
        worst_distance.0 < CARTESIAN_LIMIT_M,
        "worst point lat={} lon={} height={} error_m={} polar_direction_deg={}",
        worst_distance.1,
        worst_distance.2,
        worst_distance.3,
        worst_distance.0,
        worst_direction_deg
    );
}
