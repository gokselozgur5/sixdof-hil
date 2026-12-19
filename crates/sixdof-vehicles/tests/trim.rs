use sixdof_dynamics::{MassProperties, RigidBody6Dof, SimClock};
use sixdof_env::sum_body_wrench;
use sixdof_vehicles::{tilted_load, GearContact};

const LEVEL: RigidBody6Dof = RigidBody6Dof {
    pos_ned: [0.0; 3],
    vel_b: [0.0; 3],
    quat_nb: [1.0, 0.0, 0.0, 0.0],
    omega_b: [0.0; 3],
};

#[test]
fn reference_equilibrium_survives_integration() {
    // An 8 kg body weighs 80 N. At 0.125 m compression the spring
    // supports 40 N opposite a 40 N rotor, with equal pitch arms.
    let reference = RigidBody6Dof {
        pos_ned: [0.0, 0.0, 0.125],
        ..LEVEL
    };
    let gear = GearContact::new([-1.0, 0.0, 0.0], 0.0, 320.0, 8.0).unwrap();
    let rotor = tilted_load([1.0, 0.0, 0.0], 40.0, 0.0).unwrap();
    let mass =
        MassProperties::new(8.0, [[2.0, 0.0, 0.0], [0.0, 4.0, 0.0], [0.0, 0.0, 6.0]]).unwrap();
    let gravity = [0.0, 0.0, 10.0];
    let dt_ns = 10_000_000;
    let mut state = reference;
    let mut clock = SimClock {
        tick: 0,
        time_ns: 0,
        dt_ns,
    };
    for tick in 0..4 {
        assert_eq!((clock.tick, clock.time_ns), (tick, tick * dt_ns));
        let contact = gear
            .load(&state)
            .unwrap_or_else(|err| panic!("tick {tick}, state {state:?}: {err:?}"))
            .unwrap_or_else(|| panic!("tick {tick}, state {state:?}: missing contact"));
        let wrench = sum_body_wrench(&[rotor, contact])
            .unwrap_or_else(|err| panic!("tick {tick}, state {state:?}: {err:?}"));
        let rate = state
            .derivative(&mass, wrench, gravity)
            .unwrap_or_else(|err| {
                panic!("tick {tick}, state {state:?}, wrench {wrench:?}: {err:?}")
            });
        let accelerations = rate.vel_dot_b.into_iter().chain(rate.omega_dot_b);
        let residual = accelerations.map(f64::abs).fold(0.0, f64::max);
        eprintln!(
            "equilibrium case {}/4, acceleration residual {residual:e}, limit 1e-6",
            tick + 1
        );
        assert!(
            residual < 1e-6,
            "tick {tick}, state {state:?}, wrench {wrench:?}, residual {residual:e}"
        );
        state
            .step(&mut clock, &mass, wrench, gravity)
            .unwrap_or_else(|err| {
                panic!("tick {tick}, state {state:?}, wrench {wrench:?}: {err:?}")
            });
    }
    assert_eq!((clock.tick, clock.time_ns), (4, 4 * dt_ns));
    assert_eq!(state, reference);

    // One extra millimeter gives 0.32 N upward and -0.32 N m in pitch.
    state.pos_ned[2] = 0.126;
    let contact = gear.load(&state).unwrap().unwrap();
    let wrench = sum_body_wrench(&[rotor, contact]).unwrap();
    let rate = state.derivative(&mass, wrench, gravity).unwrap();
    let residual = rate
        .vel_dot_b
        .into_iter()
        .chain(rate.omega_dot_b)
        .zip([0.0, 0.0, -0.04, 0.0, -0.08, 0.0])
        .map(|(actual, expected)| (actual - expected).abs())
        .fold(0.0, f64::max);
    eprintln!("perturbation case 1/1, acceleration error {residual:e}, limit 1e-6");
    assert!(
        residual < 1e-6,
        "perturbed state {state:?}, wrench {wrench:?}, rate {rate:?}"
    );
}

#[test]
fn tilt_wrench_is_continuous_at_midrange_and_one_sided_at_endpoints() {
    use sixdof_vehicles::TiltError;
    use std::f64::consts::{FRAC_1_SQRT_2, FRAC_PI_2, FRAC_PI_4};

    let epsilon = 1e-8;
    // A 12 N force changes by at most 12 * epsilon N. The arm norm
    // is sqrt(38) m, giving a moment change below 7.4e-7 N m.
    let limit = 1e-6;
    let component = 12.0 * FRAC_1_SQRT_2;
    let cases = [
        (0.0, [0.0, 0.0, -12.0, -36.0, 24.0, 0.0]),
        (
            FRAC_PI_4,
            [
                component,
                0.0,
                -component,
                -3.0 * component,
                7.0 * component,
                -3.0 * component,
            ],
        ),
        (FRAC_PI_2, [12.0, 0.0, 0.0, 0.0, 60.0, -36.0]),
    ];
    for (center, expected) in cases {
        for angle in [center - epsilon, center, center + epsilon] {
            let load = tilted_load([2.0, 3.0, 5.0], 12.0, angle);
            if !(0.0..=FRAC_PI_2).contains(&angle) {
                assert_eq!(load, Err(TiltError::AngleOutOfRange), "angle {angle:e}");
                continue;
            }
            let load = load.unwrap_or_else(|err| panic!("angle {angle:e}: {err:?}"));
            let wrench =
                sum_body_wrench(&[load]).unwrap_or_else(|err| panic!("angle {angle:e}: {err:?}"));
            for (axis, (actual, reference)) in wrench
                .force_b
                .into_iter()
                .chain(wrench.torque_b)
                .zip(expected)
                .enumerate()
            {
                assert!((actual - reference).abs() < limit,
                    "angle {angle:e}, wrench component {axis}, actual {actual:e}, reference {reference:e}");
            }
        }
    }
    eprintln!("tilt cases 9, component limit {limit:e} N or N m");
}

#[test]
fn contact_wrench_is_continuous_except_for_touchdown_damping() {
    let gear = GearContact::new([2.0, 0.0, 0.0], 0.0, 64.0, 8.0).unwrap();
    let epsilon = 1e-8;
    let spring_increment = 6.4e-7;
    let limit = 1e-10;
    let cases = [
        // Stationary separation has zero limiting load on either side.
        (-epsilon, 0.0, 0.0),
        (0.0, 0.0, 0.0),
        (epsilon, 0.0, spring_increment),
        // At 1 m/s upward, 8 N damping cancels the spring at 0.125 m.
        (0.125 - epsilon, -1.0, 0.0),
        (0.125, -1.0, 0.0),
        (0.125 + epsilon, -1.0, spring_increment),
        // At 1 m/s downward, contact activates 8 N of damping abruptly.
        (-epsilon, 1.0, 0.0),
        (0.0, 1.0, 0.0),
        (epsilon, 1.0, 8.0 + spring_increment),
    ];
    for (depth, speed, reaction) in cases {
        let state = RigidBody6Dof {
            pos_ned: [0.0, 0.0, depth],
            vel_b: [0.0, 0.0, speed],
            ..LEVEL
        };
        let load = gear
            .load(&state)
            .unwrap_or_else(|err| panic!("depth {depth:e}, down speed {speed:e}: {err:?}"));
        let wrench = sum_body_wrench(load.as_slice())
            .unwrap_or_else(|err| panic!("depth {depth:e}, down speed {speed:e}: {err:?}"));
        let expected = [0.0, 0.0, -reaction, 0.0, 2.0 * reaction, 0.0];
        for (axis, (actual, reference)) in wrench
            .force_b
            .into_iter()
            .chain(wrench.torque_b)
            .zip(expected)
            .enumerate()
        {
            assert!((actual - reference).abs() < limit,
                "depth {depth:e}, down speed {speed:e}, wrench component {axis}, actual {actual:e}, reference {reference:e}");
        }
    }
    eprintln!(
        "contact cases {}, component error limit {limit:e} N or N m, touchdown jump 8 N and 16 N m",
        cases.len()
    );
}
