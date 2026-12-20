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

fn rotate(quat: [f64; 4], [vx, vy, vz]: [f64; 3]) -> [f64; 3] {
    let n = quat_norm(quat);
    let [w, x, y, z] = quat.map(|c| c / n);
    let [tx, ty, tz] = [
        2.0 * (y * vz - z * vy),
        2.0 * (z * vx - x * vz),
        2.0 * (x * vy - y * vx),
    ];
    [
        vx + w * tx + y * tz - z * ty,
        vy + w * ty + z * tx - x * tz,
        vz + w * tz + x * ty - y * tx,
    ]
}

fn action_gap(left: [f64; 4], right: [f64; 4]) -> f64 {
    [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
        .into_iter()
        .fold(0.0, |gap, axis| {
            rotate(left, axis)
                .into_iter()
                .zip(rotate(right, axis))
                .map(|(a, b)| (a - b).abs())
                .fold(gap, f64::max)
        })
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

#[test]
fn opposite_signs_match_independent_rotation_action() {
    let plus = [0.5, -0.5, 0.5, 0.5];
    let minus = plus.map(|component| -component);
    let gap = action_gap(plus, minus);
    assert!(gap < 1e-12, "opposite-sign action gap={gap:.16e}");
}

fn body(sign: f64) -> RigidBody6Dof {
    RigidBody6Dof {
        pos_ned: [0.0; 3],
        vel_b: [1.0, -0.4, 0.2],
        quat_nb: [0.5, -0.5, 0.5, 0.5].map(|c| sign * c),
        omega_b: [6.0, -4.5, 5.5],
    }
}

#[test]
fn opposite_sign_attitudes_keep_the_same_rotation_action() {
    let mass = mass();
    let mut plus = body(1.0);
    let mut minus = body(-1.0);
    let mut plus_clock = SimClock {
        tick: 0,
        time_ns: 0,
        dt_ns: 1_000_000,
    };
    let mut minus_clock = plus_clock;
    for _ in 0..20_000 {
        let tick = plus_clock.tick;
        let wrench = wrench_at(tick);
        plus.step(&mut plus_clock, &mass, wrench, [0.0, 0.0, 9.81])
            .unwrap_or_else(|error| panic!("first failing input tick {tick}: {error:?}"));
        minus
            .step(&mut minus_clock, &mass, wrench, [0.0, 0.0, 9.81])
            .unwrap_or_else(|error| panic!("first failing input tick {tick}: {error:?}"));
        let gap = action_gap(plus.quat_nb, minus.quat_nb);
        assert!(
            gap < 1e-12,
            "first failing input tick {}: action gap={gap:.16e}",
            plus_clock.tick
        );
    }
}
