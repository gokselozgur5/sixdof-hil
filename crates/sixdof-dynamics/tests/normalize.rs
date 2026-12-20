use sixdof_dynamics::{MassProperties, RigidBody6Dof, SimClock, Wrench};

fn mass() -> MassProperties {
    MassProperties::new(2.0, [[2.0, 0.0, 0.0], [0.0, 3.0, 0.0], [0.0, 0.0, 4.0]]).unwrap()
}

fn wrench_at(tick: u64) -> Wrench {
    let t = tick as f64 * 1e-3;
    Wrench {
        force_b: [0.4 * (3.0 * t).sin(), -0.3 * (2.0 * t).cos(), 0.2],
        torque_b: [
            1.2 * (7.0 * t).sin(),
            -0.9 * (5.0 * t).cos(),
            0.8 * (11.0 * t).sin(),
        ],
    }
}

fn quat_norm(quat: [f64; 4]) -> f64 {
    quat.into_iter().map(|c| c * c).sum::<f64>().sqrt()
}

#[test]
fn driven_multi_axis_motion_keeps_unit_quaternion_norm() {
    let mass = mass();
    let mut state = RigidBody6Dof {
        pos_ned: [0.0; 3],
        vel_b: [1.0, -0.4, 0.2],
        quat_nb: [0.5, -0.5, 0.5, 0.5],
        omega_b: [6.0, -4.5, 5.5],
    };
    let mut clock = SimClock {
        tick: 0,
        time_ns: 0,
        dt_ns: 1_000_000,
    };
    for _ in 0..20_000 {
        let tick = clock.tick;
        state
            .step(&mut clock, &mass, wrench_at(tick), [0.0, 0.0, 9.81])
            .unwrap_or_else(|error| panic!("first failing input tick {tick}: {error:?}"));
        let error = (quat_norm(state.quat_nb) - 1.0).abs();
        assert!(
            error < 1e-12,
            "first failing input tick {}: {error:.16e}",
            clock.tick
        );
    }
}
