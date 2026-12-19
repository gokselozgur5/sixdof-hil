use sixdof_dynamics::{SimError, Wrench};
use sixdof_env::{sum_body_wrench, AppliedLoad};

#[test]
fn opposite_offsets_reverse_arm_torque_and_preserve_intrinsic_moment() {
    let load = AppliedLoad {
        offset_b: [1.0, 2.0, 3.0],
        force_b: [4.0, 5.0, 6.0],
        torque_b: [1.0, -2.0, 2.0],
    };
    let opposite = AppliedLoad {
        offset_b: load.offset_b.map(|component| -component),
        ..load
    };

    // The positive offset contributes [-3, 6, -3] before the intrinsic moment.
    assert_eq!(
        sum_body_wrench(&[load]),
        Ok(Wrench {
            force_b: load.force_b,
            torque_b: [-2.0, 4.0, -1.0],
        })
    );
    assert_eq!(
        sum_body_wrench(&[opposite]),
        Ok(Wrench {
            force_b: load.force_b,
            torque_b: [4.0, -8.0, 5.0],
        })
    );
}

#[test]
fn symmetric_offsets_cancel_torque_and_add_force() {
    let right = AppliedLoad {
        offset_b: [0.0, 2.0, 0.0],
        force_b: [0.0, 0.0, -3.0],
        torque_b: [0.0; 3],
    };
    let left = AppliedLoad {
        offset_b: [0.0, -2.0, 0.0],
        ..right
    };

    let total = sum_body_wrench(&[right, left]).unwrap();
    assert_eq!(total.force_b, [0.0, 0.0, -6.0]);
    assert_eq!(total.torque_b, [0.0; 3]);
}

const ZERO_LOAD: AppliedLoad = AppliedLoad {
    offset_b: [0.0; 3],
    force_b: [0.0; 3],
    torque_b: [0.0; 3],
};

#[test]
fn empty_slice_yields_zero_wrench() {
    assert_eq!(
        sum_body_wrench(&[]),
        Ok(Wrench {
            force_b: [0.0; 3],
            torque_b: [0.0; 3],
        })
    );
}

#[test]
fn rejects_non_finite_load_components() {
    let err = Err(SimError::NonFiniteState);
    for value in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        let mut load = ZERO_LOAD;
        load.offset_b[0] = value;
        assert_eq!(sum_body_wrench(&[load]), err);
        load = ZERO_LOAD;
        load.force_b[1] = value;
        assert_eq!(sum_body_wrench(&[load]), err);
        load = ZERO_LOAD;
        load.torque_b[2] = value;
        assert_eq!(sum_body_wrench(&[load]), err);
    }
}

#[test]
fn rejects_overflow_in_moment_calculation_and_accumulation() {
    let cross_product_overflow = AppliedLoad {
        offset_b: [2.0, 0.0, 0.0],
        force_b: [0.0, f64::MAX, 0.0],
        ..ZERO_LOAD
    };
    let force_sum_overflow = AppliedLoad {
        offset_b: [0.0; 3],
        ..cross_product_overflow
    };
    let intrinsic_moment_overflow = AppliedLoad {
        offset_b: [1.0, 0.0, 0.0],
        torque_b: [0.0, 0.0, f64::MAX],
        ..cross_product_overflow
    };
    let moment_sum_overflow = AppliedLoad {
        torque_b: intrinsic_moment_overflow.torque_b,
        ..ZERO_LOAD
    };

    for loads in [
        &[cross_product_overflow][..],
        &[intrinsic_moment_overflow],
        &[force_sum_overflow; 2],
        &[moment_sum_overflow; 2],
    ] {
        assert_eq!(sum_body_wrench(loads), Err(SimError::NonFiniteState));
    }
}
