use sixdof_dynamics::{MassProperties, RigidBody6Dof, SimClock, Wrench};

fn check_translation(quat_nb: [f64; 4], force_b: [f64; 3], to_ned: impl Fn([f64; 3]) -> [f64; 3]) {
    let initial = RigidBody6Dof {
        pos_ned: [3.25, -7.0, 1.5],
        vel_b: [-1.5, 0.75, 2.25],
        quat_nb,
        omega_b: [0.0; 3],
    };
    let mass = MassProperties::new(2.0, [[2.0, 0.0, 0.0], [0.0, 3.0, 0.0], [0.0, 0.0, 4.0]])
        .expect("valid mass properties");
    let wrench = Wrench {
        force_b,
        torque_b: [0.0; 3],
    };
    let velocity = to_ned(initial.vel_b);
    let acceleration = to_ned(force_b.map(|force| force / 2.0));

    for dt_ns in [1_000_000_000, 125_000_000, 10_000_000] {
        let mut state = initial;
        let mut clock = SimClock {
            tick: 0,
            time_ns: 0,
            dt_ns,
        };
        for tick in 1..=1_000_000_000 / dt_ns {
            state.step(&mut clock, &mass, wrench, [0.0; 3]).unwrap_or_else(|error| {
                panic!("step failed at tick {tick}, dt {dt_ns} ns, attitude {quat_nb:?}: {error:?}")
            });
            let t = (tick * dt_ns) as f64 / 1e9;
            let actual_velocity = to_ned(state.vel_b);
            for axis in 0..3 {
                let v = velocity[axis] + acceleration[axis] * t;
                let p =
                    initial.pos_ned[axis] + velocity[axis] * t + 0.5 * acceleration[axis] * t * t;
                let (position, velocity) = (state.pos_ned[axis], actual_velocity[axis]);
                assert!(
                    (position - p).abs() <= 1e-12 && (velocity - v).abs() <= 1e-12,
                    "NED axis {axis} at tick {tick}, dt {dt_ns} ns, attitude {quat_nb:?}: position {position} expected {p}, velocity {velocity} expected {v}"
                );
            }
        }
    }
}

#[test]
fn aligned_body_matches_constant_acceleration() {
    check_translation([1.0, 0.0, 0.0, 0.0], [6.0, -4.0, 2.0], |v| v);
}

#[test]
fn yawed_body_matches_constant_acceleration_for_either_quaternion_sign() {
    let half_sqrt = std::f64::consts::FRAC_1_SQRT_2;
    for sign in [-1.0, 1.0] {
        let quat_nb = [half_sqrt, 0.0, 0.0, half_sqrt].map(|value| sign * value);
        // A positive 90-degree yaw maps forward to east and right to south.
        check_translation(quat_nb, [6.0, -4.0, 2.0], |[forward, right, down]| {
            [-right, forward, down]
        });
    }
}
