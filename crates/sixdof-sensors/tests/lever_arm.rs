use sixdof_dynamics::SimError;
use sixdof_sensors::{imu_at_offset, IdealImuSample};

const R: [f64; 3] = [0.5, 0.0, 0.0];

fn central(angular_rate_b: [f64; 3]) -> IdealImuSample {
    IdealImuSample {
        angular_rate_b,
        specific_force_b: [0.0, 0.0, -9.81],
    }
}

#[test]
fn circular_motion_adds_centripetal_force() {
    let sample = imu_at_offset(central([0.0, 0.0, 2.0]), [0.0; 3], R).unwrap();
    assert_eq!(sample.angular_rate_b, [0.0, 0.0, 2.0]);
    assert_eq!(sample.specific_force_b, [-2.0, 0.0, -9.81]);
}

#[test]
fn angular_acceleration_is_crossed_with_offset() {
    let sample = imu_at_offset(central([0.0; 3]), [0.0, 0.0, 3.0], R).unwrap();
    assert_eq!(sample.angular_rate_b, [0.0; 3]);
    assert_eq!(sample.specific_force_b, [0.0, 1.5, -9.81]);
}

#[test]
fn zero_offset_returns_central_bits() {
    let input = IdealImuSample {
        angular_rate_b: [1.0, -2.0, 3.0],
        specific_force_b: [-0.0, 0.1, -9.81],
    };
    let sample = imu_at_offset(input, [-4.0, 5.0, -6.0], [0.0; 3]).unwrap();
    let bits = |v: [f64; 3]| v.map(f64::to_bits);
    assert_eq!(bits(sample.angular_rate_b), bits(input.angular_rate_b));
    assert_eq!(bits(sample.specific_force_b), bits(input.specific_force_b));
}

#[test]
fn negated_offset_negates_correction() {
    let inputs = [([0.0, 0.0, 2.0], [0.0; 3]), ([0.0; 3], [0.0, 0.0, 3.0])];
    for (omega, alpha) in inputs {
        let input = central(omega);
        let correction = |r| {
            let out = imu_at_offset(input, alpha, r).unwrap();
            std::array::from_fn::<_, 3, _>(|i| out.specific_force_b[i] - input.specific_force_b[i])
        };
        assert_eq!(correction(R.map(|x| -x)), correction(R).map(|x| -x));
    }
}

#[test]
fn non_finite_values_are_rejected() {
    let rejected = Err(SimError::NonFiniteState);
    for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        for axis in 0..3 {
            let mut v = [0.0; 3];
            v[axis] = bad;
            assert_eq!(imu_at_offset(central([0.0; 3]), v, R), rejected);
            assert_eq!(imu_at_offset(central([0.0; 3]), [0.0; 3], v), rejected);
        }
    }
    // Finite inputs whose centripetal term overflows.
    let fast = central([1e200, 0.0, 0.0]);
    assert_eq!(imu_at_offset(fast, [0.0; 3], [0.0, 1.0, 0.0]), rejected);
}

#[test]
fn oblique_vectors_use_both_full_cross_products() {
    let input = IdealImuSample {
        angular_rate_b: [1.0, 2.0, 3.0],
        specific_force_b: [1.0, 2.0, -9.5],
    };
    let sample = imu_at_offset(input, [0.5, -1.0, 2.0], [0.5, -0.25, 2.0]).unwrap();
    assert_eq!(sample.angular_rate_b, [1.0, 2.0, 3.0]);
    assert_eq!(sample.specific_force_b, [-1.5, 17.5, -19.125]);
}
