use sixdof_env::ActuatorLag;

#[test]
fn constant_command_matches_the_continuous_response_across_tick_partitions() {
    let initial = -0.5;
    let command = 1.5;
    let tick_ns = 125_000_000;
    // The initial speed is 4 units/s and falls as the position approaches the command.
    let mut whole = ActuatorLag::new(initial, [-2.0, 2.0], 5.0, 0.5).unwrap();
    let mut partitioned = whole;

    whole.step(command, 4 * tick_ns).unwrap();
    for _ in 0..4 {
        partitioned.step(command, tick_ns).unwrap();
    }

    // Half a second is one time constant, leaving 1/e of the initial gap.
    let expected = command + (initial - command) / std::f64::consts::E;
    for (partition, actual) in [
        ("whole", whole.position()),
        ("split", partitioned.position()),
    ] {
        assert!(
            (actual - expected).abs() < 1e-14,
            "{partition}: expected {expected}, got {actual}"
        );
    }
}

#[test]
fn zero_duration_preserves_the_evolved_position() {
    let mut actuator = ActuatorLag::new(0.0, [-2.0, 2.0], 5.0, 0.5).unwrap();
    let advanced = actuator.step(1.0, 125_000_000).unwrap();
    assert!(advanced > 0.0);

    assert_eq!(actuator.step(-1.0, 0), Ok(advanced));
    assert_eq!(actuator.position(), advanced);
}
