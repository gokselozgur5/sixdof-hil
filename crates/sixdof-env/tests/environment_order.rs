use sixdof_dynamics::SimError;
use sixdof_env::{sum_body_wrench, AppliedLoad};

const fn axial_load(force: f64) -> AppliedLoad {
    AppliedLoad {
        offset_b: [0.0; 3],
        force_b: [force, 0.0, 0.0],
        torque_b: [0.0; 3],
    }
}

#[test]
fn stable_slots_define_reduction_order() {
    let large = 18_014_398_509_481_984.0; // 2^54
    let loads = [axial_load(large), axial_load(-large), axial_load(1.0)];
    // The raw reverse sum loses the unit term before the large terms cancel.
    let reversed = sum_body_wrench(&[loads[2], loads[1], loads[0]]).unwrap();
    assert_eq!(reversed.force_b, [0.0; 3]);

    // The offline caller registers by slot and submits in slot order.
    for registration in [[0, 1, 2], [2, 1, 0]] {
        let mut slots = [axial_load(0.0); 3];
        for slot in registration {
            slots[slot] = loads[slot];
        }
        let actual = sum_body_wrench(&slots).unwrap();
        let expected = [[1.0_f64, 0.0, 0.0], [0.0; 3]];
        assert_eq!(
            [actual.force_b, actual.torque_b].map(|axis| axis.map(f64::to_bits)),
            expected.map(|axis| axis.map(f64::to_bits))
        );
    }
}

#[test]
fn invalid_contributor_prevents_a_combined_wrench() {
    let loads = [axial_load(1.0), axial_load(f64::NAN), axial_load(-1.0)];
    let invalid = Err(SimError::NonFiniteState);
    assert_eq!(sum_body_wrench(&loads), invalid);
    // The caller locates the invalid slot by replaying individual loads.
    let slot = loads
        .iter()
        .position(|load| sum_body_wrench(std::slice::from_ref(load)) == invalid);
    assert_eq!(slot, Some(1));
}
