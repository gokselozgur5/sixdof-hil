use sixdof_dynamics::{SimError, Wrench};

const ORIGINAL: Wrench = Wrench {
    force_b: [1.0, 2.0, 3.0],
    torque_b: [2.0, 3.0, 5.0],
};
const SHIFTED: Wrench = Wrench {
    force_b: [1.0, 2.0, 3.0],
    torque_b: [10.0, 14.0, -5.0],
};

#[test]
fn equivalent_load_about_two_origins() {
    // The arm cross force is [-8, -11, 10].
    let shifted = ORIGINAL.translated([4.0, -2.0, 1.0]).unwrap();
    assert_eq!(shifted, SHIFTED);
    assert_eq!(shifted.translated([-4.0, 2.0, -1.0]).unwrap(), ORIGINAL);
}

#[test]
fn zero_moment_arm_preserves_wrench() {
    assert_eq!(ORIGINAL.translated([0.0; 3]).unwrap(), ORIGINAL);
}

#[test]
fn rejects_non_finite_input_and_overflow() {
    let invalid_wrenches = [
        Wrench {
            force_b: [f64::NAN, 0.0, 0.0],
            ..ORIGINAL
        },
        Wrench {
            torque_b: [0.0, f64::INFINITY, 0.0],
            ..ORIGINAL
        },
    ];
    for invalid in invalid_wrenches {
        assert_eq!(invalid.translated([0.0; 3]), Err(SimError::NonFiniteState));
    }
    for arm in [[f64::NAN, 0.0, 0.0], [f64::MAX, 0.0, 0.0]] {
        assert_eq!(ORIGINAL.translated(arm), Err(SimError::NonFiniteState));
    }
}
