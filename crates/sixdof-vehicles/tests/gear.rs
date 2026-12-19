use sixdof_dynamics::RigidBody6Dof;
use sixdof_env::sum_body_wrench;
use sixdof_vehicles::GearContact;

const LEVEL: RigidBody6Dof = RigidBody6Dof {
    pos_ned: [0.0; 3],
    vel_b: [0.0; 3],
    quat_nb: [1.0, 0.0, 0.0, 0.0],
    omega_b: [0.0; 3],
};

#[test]
fn static_compression_balances_weight_with_expected_arm_moment() {
    let gear = GearContact::new([2.0, 3.0, 1.0], 4.0, 800.0, 20.0).unwrap();
    // A 10 kg mass at 10 m/s² requires 100 N and compresses the gear by 0.125 m.
    let state = RigidBody6Dof {
        pos_ned: [0.0, 0.0, 4.0 - 1.0 + 0.125],
        ..LEVEL
    };
    let load = gear.load(&state).unwrap().unwrap();
    assert_eq!(load.offset_b, [2.0, 3.0, 1.0]);
    assert_eq!(load.torque_b, [0.0; 3]);
    let wrench = sum_body_wrench(&[load]).unwrap();
    assert_eq!(wrench.force_b, [0.0, 0.0, -100.0]);
    assert_eq!(wrench.torque_b, [-300.0, 200.0, 0.0]);
}
