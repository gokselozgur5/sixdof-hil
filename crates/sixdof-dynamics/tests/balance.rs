use sixdof_dynamics::Wrench;

#[test]
fn power_pairs_force_with_velocity_and_torque_with_rate() {
    let wrench = Wrench {
        force_b: [4.0, 0.0, 0.0],
        torque_b: [0.0, 0.0, 5.0],
    };
    let power = wrench.power([3.0, 0.0, 0.0], [0.0, 0.0, 2.0]);
    assert_eq!(power, Ok((12.0, 10.0)));
}
