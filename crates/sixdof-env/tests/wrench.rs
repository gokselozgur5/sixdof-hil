use sixdof_dynamics::Wrench;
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
