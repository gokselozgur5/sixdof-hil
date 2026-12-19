use sixdof_dynamics::Wrench;
use sixdof_env::{sum_body_wrench, AppliedLoad};
use sixdof_vehicles::{tilted_load, TiltError};
use std::f64::consts::FRAC_PI_2;

const OFFSET_B: [f64; 3] = [2.0, 3.0, 5.0];
const THRUST_N: f64 = 12.0;

#[test]
fn endpoints_match_fixed_vertical_and_horizontal_loads() {
    let fixtures = [
        (0.0, [0.0, 0.0, -12.0], [-36.0, 24.0, 0.0]),
        (FRAC_PI_2, [12.0, 0.0, 0.0], [0.0, 60.0, -36.0]),
    ];

    for (angle, force_b, torque_b) in fixtures {
        let load = tilted_load(OFFSET_B, THRUST_N, angle).unwrap();
        assert_eq!(
            load,
            AppliedLoad {
                offset_b: OFFSET_B,
                force_b,
                torque_b: [0.0; 3],
            }
        );
        assert_eq!(
            sum_body_wrench(&[load]).unwrap(),
            Wrench { force_b, torque_b }
        );
    }
}

#[test]
fn tilt_sweep_preserves_thrust_and_application_point_with_continuous_wrench() {
    const STEPS: u32 = 128;
    let step_rad = FRAC_PI_2 / f64::from(STEPS);
    let mut previous: Option<Wrench> = None;

    for tick in 0..=STEPS {
        let load = tilted_load(OFFSET_B, THRUST_N, f64::from(tick) * step_rad).unwrap();
        assert_eq!(load.offset_b, OFFSET_B);
        assert_eq!(load.torque_b, [0.0; 3]);
        let wrench = sum_body_wrench(&[load]).unwrap();
        let [forward, right, down] = wrench.force_b;
        assert!((forward.hypot(down) - THRUST_N).abs() < 1e-12);
        assert_eq!(right, 0.0);
        assert!(forward >= 0.0 && down <= 0.0);

        if let Some(prior) = previous {
            for axis in 0..3 {
                assert!((wrench.force_b[axis] - prior.force_b[axis]).abs() <= THRUST_N * step_rad);
                // The moment change is bounded by the arm norm times the force change.
                let moment_bound = 38.0_f64.sqrt() * THRUST_N * step_rad;
                assert!((wrench.torque_b[axis] - prior.torque_b[axis]).abs() <= moment_bound);
            }
        }
        if tick == STEPS / 2 {
            let component = THRUST_N * std::f64::consts::FRAC_1_SQRT_2;
            assert!((forward - component).abs() < 1e-12);
            assert!((down + component).abs() < 1e-12);
            for (actual, expected) in wrench.torque_b.into_iter().zip([-3.0, 7.0, -3.0]) {
                assert!((actual - expected * component).abs() < 1e-12);
            }
        }
        previous = Some(wrench);
    }
}

#[test]
fn rejects_invalid_tilt_inputs() {
    for nonfinite in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        for axis in 0..3 {
            let mut offset = OFFSET_B;
            offset[axis] = nonfinite;
            assert_eq!(
                tilted_load(offset, THRUST_N, 0.0),
                Err(TiltError::NonFiniteInput)
            );
        }
        assert_eq!(
            tilted_load(OFFSET_B, nonfinite, 0.0),
            Err(TiltError::NonFiniteInput)
        );
        assert_eq!(
            tilted_load(OFFSET_B, THRUST_N, nonfinite),
            Err(TiltError::NonFiniteInput)
        );
    }

    assert_eq!(
        tilted_load(OFFSET_B, -1.0, 0.0),
        Err(TiltError::NegativeThrust)
    );
    for angle in [-f64::EPSILON, FRAC_PI_2 + f64::EPSILON] {
        assert_eq!(
            tilted_load(OFFSET_B, THRUST_N, angle),
            Err(TiltError::AngleOutOfRange)
        );
    }
}

#[test]
fn zero_thrust_preserves_the_application_point() {
    let load = tilted_load(OFFSET_B, 0.0, FRAC_PI_2 / 2.0).unwrap();
    assert_eq!(load.offset_b, OFFSET_B);
    assert_eq!(load.force_b, [0.0; 3]);
    assert_eq!(load.torque_b, [0.0; 3]);
}
