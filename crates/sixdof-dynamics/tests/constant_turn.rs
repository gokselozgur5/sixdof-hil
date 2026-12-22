use sixdof_dynamics::{MassProperties, RigidBody6Dof, SimClock, Wrench};
use std::f64::consts::FRAC_PI_2;

#[test]
fn force_free_velocity_rotates_in_body_axes_without_changing_speed() {
    const STEPS: u64 = 100;
    const DT_NS: u64 = 10_000_000;
    const TOLERANCE: f64 = 1e-8;

    let mut state = RigidBody6Dof {
        pos_ned: [0.0; 3],
        vel_b: [1.0, 0.0, 0.0],
        quat_nb: [1.0, 0.0, 0.0, 0.0],
        omega_b: [0.0, 0.0, FRAC_PI_2],
    };
    let mut clock = SimClock {
        tick: 0,
        time_ns: 0,
        dt_ns: DT_NS,
    };
    let mass =
        MassProperties::new(1.0, [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]).unwrap();
    let wrench = Wrench {
        force_b: [0.0; 3],
        torque_b: [0.0; 3],
    };

    for tick in 1..=STEPS {
        state.step(&mut clock, &mass, wrench, [0.0; 3]).unwrap();

        // The inertial +X unit vector has these components in axes yawed by angle.
        let angle = FRAC_PI_2 * tick as f64 / STEPS as f64;
        let expected = [angle.cos(), -angle.sin(), 0.0];
        let [forward, right, down] = state.vel_b;
        let speed = forward.hypot(right).hypot(down);
        assert!(
            (speed - 1.0).abs() < TOLERANCE,
            "tick {tick}: speed {speed}"
        );
        for (axis, (actual, expected)) in state.vel_b.into_iter().zip(expected).enumerate() {
            assert!(
                (actual - expected).abs() < TOLERANCE,
                "tick {tick}, axis {axis}: expected {expected}, got {actual}"
            );
        }
    }
}
