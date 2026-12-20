use sixdof_dynamics::{MassProperties, RigidBody6Dof, SimClock, Wrench};
use sixdof_env::sum_body_wrench;
use sixdof_vehicles::GearContact;

const MASS_KG: f64 = 2.0;
const GRAVITY_M_S2: f64 = 10.0;
const STIFFNESS_N_PER_M: f64 = 800.0;
const DROP_M: f64 = 0.2;
const DT_NS: u64 = 100_000;
const DT_S: f64 = 1e-4;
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

fn mechanical_energy_j(state: &RigidBody6Dof) -> f64 {
    let speed2 = state.vel_b.iter().map(|speed| speed * speed).sum::<f64>();
    let compression_m = state.pos_ned[2].max(0.0);
    0.5 * MASS_KG * speed2 - MASS_KG * GRAVITY_M_S2 * state.pos_ned[2]
        + 0.5 * STIFFNESS_N_PER_M * compression_m * compression_m
}

fn drop_once(damping_n_s_per_m: f64) -> (f64, f64, f64, f64, f64, f64) {
    let gear = GearContact::new([0.0; 3], 0.0, STIFFNESS_N_PER_M, damping_n_s_per_m).unwrap();
    let mass =
        MassProperties::new(MASS_KG, [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]).unwrap();
    let mut state = START;
    let mut clock = SimClock {
        tick: 0,
        time_ns: 0,
        dt_ns: DT_NS,
    };
    let mut max_down_m: f64 = 0.0;
    let mut spring_j: f64 = 0.0;
    let mut work_j = 0.0;
    let initial_j = mechanical_energy_j(&state);
    let mut gain_j: f64 = 0.0;
    let mut contacted = false;
    let mut impact_m_s = 0.0;
    let mut rebound_m_s = 0.0;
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
        let compression_m = state.pos_ned[2].max(0.0);
        spring_j = spring_j.max(0.5 * STIFFNESS_N_PER_M * compression_m * compression_m);
        if load.is_some() {
            if !contacted {
                impact_m_s = state.vel_b[2];
                contacted = true;
            }
            work_j += damping_n_s_per_m * state.vel_b[2] * state.vel_b[2] * DT_S;
        } else if contacted && rebound_m_s == 0.0 {
            rebound_m_s = -state.vel_b[2];
        }
        gain_j = gain_j.max(mechanical_energy_j(&state) + work_j - initial_j);
        state
            .step(&mut clock, &mass, wrench, [0.0, 0.0, GRAVITY_M_S2])
            .unwrap();
    }
    (
        max_down_m,
        spring_j,
        work_j,
        gain_j,
        impact_m_s,
        rebound_m_s,
    )
}

#[test]
fn drop_distinguishes_restitution_from_damping() {
    let undamped = drop_once(0.0);
    let damped = drop_once(20.0);
    let impact = (2.0 * GRAVITY_M_S2 * DROP_M).sqrt();
    assert!((undamped.4 - impact).abs() < 2e-3);
    assert!((undamped.5 / undamped.4 - 1.0).abs() < 0.01);
    assert!(damped.5 / damped.4 < 0.5);
    assert!(damped.5 < undamped.5);
    assert_eq!(undamped.2, 0.0);
    assert!(damped.2 > 3.0);
}

#[test]
fn drop_rejects_spontaneous_energy_gain() {
    assert!(drop_once(0.0).3 < 0.03);
    assert!(drop_once(20.0).3 < 0.03);
}

#[test]
fn drop_matches_independent_max_compression() {
    assert!((drop_once(0.0).0 - independent_max_compression_m()).abs() < 2e-4);
}

#[test]
fn drop_tracks_spring_energy_and_damping_work() {
    let expected_j = 0.5 * STIFFNESS_N_PER_M * independent_max_compression_m().powi(2);
    let undamped = drop_once(0.0);
    let damped = drop_once(20.0);
    assert!((undamped.1 - expected_j).abs() < 0.02);
    assert_eq!(undamped.2, 0.0);
    assert!(damped.2 > 3.0);
}
