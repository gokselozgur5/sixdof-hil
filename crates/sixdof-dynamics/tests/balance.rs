use sixdof_dynamics::{MassProperties, RigidBody6Dof, SimError, Wrench};

#[test]
fn power_pairs_force_with_velocity_and_torque_with_rate() {
    let wrench = Wrench {
        force_b: [4.0, 0.0, 0.0],
        torque_b: [0.0, 0.0, 5.0],
    };
    let power = wrench.power([3.0, 0.0, 0.0], [0.0, 0.0, 2.0]);
    assert_eq!(power, Ok((12.0, 10.0)));
}

const INERTIA: [[f64; 3]; 3] = [[2.0, 0.5, 0.0], [0.5, 3.0, 0.0], [0.0, 0.0, 4.0]];

const COUPLED: RigidBody6Dof = RigidBody6Dof {
    pos_ned: [0.0; 3],
    vel_b: [1.0, 2.0, 3.0],
    quat_nb: [1.0, 0.0, 0.0, 0.0],
    omega_b: [1.0, 2.0, 3.0],
};

#[test]
fn kinetic_energy_rate_matches_power_for_a_coupled_state() {
    let mass = MassProperties::new(2.0, INERTIA).unwrap();
    let wrench = Wrench {
        force_b: [4.0, 5.0, 6.0],
        torque_b: [7.0, 8.0, 9.0],
    };
    let power = wrench.power(COUPLED.vel_b, COUPLED.omega_b);
    assert_eq!(power, Ok((32.0, 50.0)));

    let rates = COUPLED.derivative(&mass, wrench, [0.0; 3]).unwrap();
    let momentum_rate = mass.inertia_mul(rates.omega_dot_b).unwrap();
    let energy_rate =
        mass.mass() * dot(COUPLED.vel_b, rates.vel_dot_b) + dot(COUPLED.omega_b, momentum_rate);
    assert!((energy_rate - 82.0).abs() < 1e-9, "{energy_rate}");
}

#[test]
fn gyroscopic_term_performs_no_work_off_the_principal_axes() {
    let mass = MassProperties::new(2.0, INERTIA).unwrap();
    let [a, b, c] = COUPLED.omega_b;
    let [x, y, z] = mass.inertia_mul(COUPLED.omega_b).unwrap();
    let gyroscopic = [b * z - c * y, c * x - a * z, a * y - b * x];
    assert_eq!(gyroscopic, [4.5, -3.0, 0.5]);
    assert!(dot(COUPLED.omega_b, gyroscopic).abs() < 1e-12);
}

fn dot(left: [f64; 3], right: [f64; 3]) -> f64 {
    left.into_iter().zip(right).map(|(l, r)| l * r).sum()
}

#[test]
fn power_rejects_non_finite_input_and_overflow() {
    let wrench = Wrench {
        force_b: [2.0, 0.0, 0.0],
        torque_b: [0.0, 0.0, 2.0],
    };
    let huge = [f64::MAX, 0.0, f64::MAX];
    for (velocity, rate) in [
        ([f64::NAN, 0.0, 0.0], [0.0; 3]),
        ([0.0; 3], [0.0, f64::INFINITY, 0.0]),
        (huge, [0.0; 3]),
        ([0.0; 3], huge),
    ] {
        assert_eq!(wrench.power(velocity, rate), Err(SimError::NonFiniteState));
    }
}
