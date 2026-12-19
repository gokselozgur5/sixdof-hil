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
        let contact = gear.load(&state).unwrap().unwrap();
        let wrench = sum_body_wrench(&[rotor, contact]).unwrap();
        let rate = state.derivative(&mass, wrench, gravity).unwrap();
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
        state.step(&mut clock, &mass, wrench, gravity).unwrap();
    }
    assert_eq!(state, reference);
}
