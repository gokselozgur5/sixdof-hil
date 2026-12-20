use sixdof_dynamics::{MassProperties, RigidBody6Dof, SimClock, Wrench};
use sixdof_env::sum_body_wrench;
use sixdof_vehicles::GearContact;

const MASS_KG: f64 = 2.0;
const GRAVITY_M_S2: f64 = 10.0;
const STIFFNESS_N_PER_M: f64 = 800.0;
const DROP_M: f64 = 0.2;
const DT_NS: u64 = 100_000;
const START: RigidBody6Dof = RigidBody6Dof {
    pos_ned: [0.0, 0.0, -DROP_M],
    vel_b: [0.0; 3],
    quat_nb: [1.0, 0.0, 0.0, 0.0],
    omega_b: [0.0; 3],
};

fn independent_max_compression_m() -> f64 {
    let weight_n = MASS_KG * GRAVITY_M_S2;
    let disc = weight_n * weight_n + 2.0 * STIFFNESS_N_PER_M * MASS_KG * GRAVITY_M_S2 * DROP_M;
    (weight_n + disc.sqrt()) / STIFFNESS_N_PER_M
}

#[test]
fn independent_compression_balances_drop_energy() {
    let compression_m = independent_max_compression_m();
    let spring_j = 0.5 * STIFFNESS_N_PER_M * compression_m * compression_m;
    let gravity_j = MASS_KG * GRAVITY_M_S2 * (DROP_M + compression_m);
    assert!(compression_m > 0.0);
    assert!((spring_j - gravity_j).abs() < 1e-12);
}

fn drop_max_down_m() -> f64 {
    let gear = GearContact::new([0.0; 3], 0.0, STIFFNESS_N_PER_M, 0.0).unwrap();
    let mass =
        MassProperties::new(MASS_KG, [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]).unwrap();
    let mut state = START;
    let mut clock = SimClock {
        tick: 0,
        time_ns: 0,
        dt_ns: DT_NS,
    };
    let mut max_down_m: f64 = 0.0;
    for _ in 0..4_000 {
        let load = gear.load(&state).unwrap();
        let wrench = load.map_or(
            Wrench {
                force_b: [0.0; 3],
                torque_b: [0.0; 3],
            },
            |contact| sum_body_wrench(&[contact]).unwrap(),
        );
        max_down_m = max_down_m.max(state.pos_ned[2]);
        state
            .step(&mut clock, &mass, wrench, [0.0, 0.0, GRAVITY_M_S2])
            .unwrap();
    }
    max_down_m
}

#[test]
fn drop_matches_independent_max_compression() {
    assert!((drop_max_down_m() - independent_max_compression_m()).abs() < 2e-4);
}
