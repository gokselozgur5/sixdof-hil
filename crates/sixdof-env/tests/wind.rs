use sixdof_dynamics::SimError;
use sixdof_env::{relative_air_velocity, wind_shear_ned, WindShearError};

const IDENTITY: [f64; 4] = [1.0, 0.0, 0.0, 0.0];
const CEILING_WIND_NED: [f64; 3] = [16.0, 8.0, -4.0];

fn sample(height_m: f64) -> [f64; 3] {
    wind_shear_ned(height_m, 2.0, 32.0, CEILING_WIND_NED).unwrap()
}

#[test]
fn shear_at_two_heights_resolves_into_body_airflow() {
    let half_sqrt = std::f64::consts::FRAC_1_SQRT_2;
    let yaw_east = [half_sqrt, 0.0, 0.0, half_sqrt];
    let body_velocity = [5.0, 6.0, 7.0];
    // At 90 degrees of yaw, NED [n, e, d] becomes body [e, -n, d].
    for (height_m, expected_wind, expected_airflow) in [
        (8.0, [4.0, 2.0, -1.0], [3.0, 10.0, 8.0]),
        (24.0, [12.0, 6.0, -3.0], [-1.0, 18.0, 10.0]),
    ] {
        let wind = sample(height_m);
        assert_eq!(wind, expected_wind);
        let airflow = relative_air_velocity(body_velocity, wind, yaw_east).unwrap();
        for (actual, expected) in airflow.into_iter().zip(expected_airflow) {
            assert!((actual - expected).abs() < 1e-12);
        }
    }
}

#[test]
fn ground_floor_and_ceiling_bound_the_wind() {
    let floor_wind = [1.0, 0.5, -0.25];
    for height_m in [-100.0, 0.0, 1.0, 2.0] {
        assert_eq!(sample(height_m), floor_wind);
    }
    assert_eq!(sample(32.0), CEILING_WIND_NED);
    assert_eq!(sample(f64::MAX), CEILING_WIND_NED);

    let matched = relative_air_velocity(floor_wind, sample(0.0), IDENTITY).unwrap();
    let still = relative_air_velocity([0.0; 3], [0.0; 3], IDENTITY).unwrap();
    assert_eq!(matched, [0.0; 3]);
    assert_eq!(matched, still);
}

#[test]
fn shear_rejects_invalid_inputs() {
    for (height, floor, ceiling, wind) in [
        (f64::NAN, 2.0, 32.0, CEILING_WIND_NED),
        (2.0, f64::NEG_INFINITY, 32.0, CEILING_WIND_NED),
        (2.0, 2.0, f64::INFINITY, CEILING_WIND_NED),
        (2.0, 2.0, 32.0, [0.0, f64::NAN, 0.0]),
    ] {
        assert_eq!(
            wind_shear_ned(height, floor, ceiling, wind),
            Err(WindShearError::NonFiniteInput)
        );
    }
    for (floor, ceiling) in [(-1.0, 32.0), (0.0, 32.0), (2.0, 2.0), (3.0, 2.0)] {
        assert_eq!(
            wind_shear_ned(2.0, floor, ceiling, CEILING_WIND_NED),
            Err(WindShearError::InvalidHeightBounds)
        );
    }
}

#[test]
fn airflow_rejects_invalid_inputs_and_overflow() {
    assert_eq!(
        relative_air_velocity([0.0; 3], [0.0; 3], [0.0; 4]),
        Err(SimError::QuaternionDegenerate)
    );
    for (body, wind, attitude) in [
        ([f64::NAN; 3], [0.0; 3], IDENTITY),
        ([0.0; 3], [f64::INFINITY; 3], IDENTITY),
        ([0.0; 3], [0.0; 3], [f64::NAN; 4]),
        ([f64::MAX, 0.0, 0.0], [-f64::MAX, 0.0, 0.0], IDENTITY),
    ] {
        assert_eq!(
            relative_air_velocity(body, wind, attitude),
            Err(SimError::NonFiniteState)
        );
    }
}
