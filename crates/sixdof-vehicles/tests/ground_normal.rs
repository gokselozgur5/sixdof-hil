use sixdof_vehicles::GearContact;

fn level_gear() -> GearContact {
    GearContact::new([0.0; 3], 0.0, 100.0, 4.0).unwrap()
}

#[test]
fn downward_or_horizontal_normal_is_rejected() {
    for normal in [[0.0, 0.0, 1.0], [1.0, 0.0, 0.0]] {
        assert!(level_gear().with_normal(normal).is_err(), "{normal:?}");
    }
}
