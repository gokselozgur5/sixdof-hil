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

#[test]
fn touchdown_trace_clamps_during_rebound_and_clears_at_separation() {
    use sixdof_dynamics::SimClock;

    let gear = GearContact::new([0.0; 3], 0.0, 80.0, 4.0).unwrap();
    let mut clock = SimClock {
        tick: 0,
        time_ns: 0,
        dt_ns: 125_000_000,
    };
    // Prescribed point depth and down velocity at consecutive ticks.
    let samples = [
        (-0.125, 1.0),
        (0.0, 1.0),
        (0.125, 1.0),
        (0.1875, 0.0),
        (0.125, -1.0),
        (0.03125, -1.0),
        (0.0, -1.0),
        (-0.125, -1.0),
    ];
    let trace = samples.map(|(down, speed)| {
        let state = RigidBody6Dof {
            pos_ned: [0.0, 0.0, down],
            vel_b: [0.0, 0.0, speed],
            ..LEVEL
        };
        let reaction = gear.load(&state).unwrap().map(|load| -load.force_b[2]);
        let record = (clock.tick, clock.time_ns, reaction);
        clock.advance().unwrap();
        record
    });
    assert_eq!(
        trace,
        [
            (0, 0, None),
            (1, 125_000_000, None),
            (2, 250_000_000, Some(14.0)),
            (3, 375_000_000, Some(15.0)),
            (4, 500_000_000, Some(6.0)),
            (5, 625_000_000, None),
            (6, 750_000_000, None),
            (7, 875_000_000, None),
        ]
    );
}

#[test]
fn tilted_contact_projects_offset_velocity_and_force_between_frames() {
    let gear = GearContact::new([2.0, 1.0, 0.0], 0.5, 80.0, 4.0).unwrap();
    // A quarter roll maps body right to NED down. Yaw adds 2 m/s to
    // the point's rightward speed, giving 40 N spring and 12 N damping.
    let state = RigidBody6Dof {
        quat_nb: [1.0, 1.0, 0.0, 0.0],
        vel_b: [0.0, 1.0, 0.0],
        omega_b: [0.0, 0.0, 1.0],
        ..LEVEL
    };
    let load = gear.load(&state).unwrap().unwrap();
    let wrench = sum_body_wrench(&[load]).unwrap();
    for (actual, expected) in wrench.force_b.into_iter().zip([0.0, -52.0, 0.0]) {
        assert!((actual - expected).abs() < 1e-12);
    }
    for (actual, expected) in wrench.torque_b.into_iter().zip([0.0, 0.0, -104.0]) {
        assert!((actual - expected).abs() < 1e-12);
    }
}

#[test]
fn rejects_invalid_gear_parameters() {
    use sixdof_vehicles::GearError;

    for input in [
        GearContact::new([f64::NAN, 0.0, 0.0], 0.0, 1.0, 0.0),
        GearContact::new([0.0; 3], f64::INFINITY, 1.0, 0.0),
        GearContact::new([0.0; 3], 0.0, f64::NAN, 0.0),
        GearContact::new([0.0; 3], 0.0, 1.0, f64::NEG_INFINITY),
    ] {
        assert_eq!(input, Err(GearError::NonFiniteParameter));
    }
    for stiffness in [0.0, -1.0] {
        assert_eq!(
            GearContact::new([0.0; 3], 0.0, stiffness, 0.0),
            Err(GearError::NonPositiveStiffness)
        );
    }
    assert_eq!(
        GearContact::new([0.0; 3], 0.0, 1.0, -1.0),
        Err(GearError::NegativeDamping)
    );
}

#[test]
fn rejects_invalid_state_and_nonfinite_contact_arithmetic() {
    use sixdof_dynamics::SimError;
    use sixdof_vehicles::GearError;

    let gear = GearContact::new([2.0, 0.0, 0.0], 0.0, 2.0, 2.0).unwrap();
    let penetrating = RigidBody6Dof {
        pos_ned: [0.0, 0.0, 1.0],
        ..LEVEL
    };
    let degenerate = RigidBody6Dof {
        quat_nb: [0.0; 4],
        ..LEVEL
    };
    assert_eq!(
        gear.load(&degenerate),
        Err(GearError::Dynamics(SimError::QuaternionDegenerate))
    );

    let invalid = [
        RigidBody6Dof {
            vel_b: [f64::NAN, 0.0, 0.0],
            ..LEVEL
        },
        RigidBody6Dof {
            pos_ned: [0.0, 0.0, f64::MAX],
            ..LEVEL
        },
        RigidBody6Dof {
            omega_b: [0.0, f64::MAX, 0.0],
            ..penetrating
        },
        RigidBody6Dof {
            vel_b: [0.0, 0.0, -f64::MAX],
            ..penetrating
        },
    ];
    for state in invalid {
        assert_eq!(
            gear.load(&state),
            Err(GearError::Dynamics(SimError::NonFiniteState))
        );
    }
}
