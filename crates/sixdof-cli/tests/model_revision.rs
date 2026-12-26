use sixdof_cli::{
    restore_checkpoint, run_batch, save_checkpoint, CaseManifest, CaseState, ControllerAdapter,
    Scenario, Simulation, CHECKPOINT_MODEL_REVISION,
};
use sixdof_dynamics::{ned_to_body, MassProperties, RigidBody6Dof, SimClock, Wrench};

/// Tick, time_ns, then the bits of `position_ned` and `velocity_body`.
type Record = [u64; 8];

/// Results per model revision. Append an entry for a new revision; never edit one.
#[rustfmt::skip]
const REFERENCE: &[(u32, [Record; 3])] = &[(1, [
    [10, 3_000_000_000, 0x3fd3_acf5_13ea_3937, 0, 0x4013_9eb8_51eb_851f,
        0x3fd3_acf5_13ea_3938, 0, 0x4023_9eb8_51eb_851f],
    [10, 3_000_000_000, 0x3fde_eb99_1317_f5b4, 0, 0x4013_9eb8_51eb_851f,
        0x3fde_eb99_1317_f5b4, 0, 0x4023_9eb8_51eb_851f],
    [10, 3_000_000_000, 0xbfe5_c407_3313_6643, 0, 0x4013_9eb8_51eb_851f,
        0xbfe5_c407_3313_6644, 0, 0x4023_9eb8_51eb_851f],
])];

/// Runs cases 0..=2 of the `tests/sweep.rs` scenario for one second each.
fn current_results() -> [CaseState; 3] {
    let scenario = Scenario::from_toml(
        r#"
seed = 42
start_time = { value = 2, unit = "s" }
time_step = { value = 100, unit = "ms" }
sensors = [{ id = "imu", period = { value = 100, unit = "ms" } }]
"#,
    )
    .unwrap();
    let cases = [0, 1, 2].map(|index| CaseManifest::new(scenario.seed, index, 1_000_000_000));
    let reports = run_batch(&scenario, cases);
    std::array::from_fn(|case| reports[case].outcome.unwrap())
}

/// Guards the recording: a broken model must not become the reference.
#[test]
fn results_match_the_closed_form() {
    let forward_speeds = [0.30743147797410897, 0.4831297575436466, -0.6801792142461598];
    for (state, v0) in current_results().into_iter().zip(forward_speeds) {
        assert_eq!((state.tick, state.time_ns), (10, 3_000_000_000));
        let actual = state.position_ned.into_iter().chain(state.velocity_body);
        for (actual, expected) in actual.zip([v0, 0.0, 4.905, v0, 0.0, 9.81]) {
            assert!((actual - expected).abs() <= 1e-12, "{actual} != {expected}");
        }
    }
}

#[test]
fn results_change_only_with_a_new_model_revision() {
    let (revision, expected) = REFERENCE.last().unwrap();
    assert_eq!(
        *revision, CHECKPOINT_MODEL_REVISION,
        "append the results of the new model revision to REFERENCE"
    );
    let actual = current_results().map(|state| {
        let [n, e, d] = state.position_ned.map(f64::to_bits);
        let [u, v, w] = state.velocity_body.map(f64::to_bits);
        [state.tick, state.time_ns, n, e, d, u, v, w]
    });
    assert_eq!(
        actual, *expected,
        "results changed: raise CHECKPOINT_MODEL_REVISION and append an entry"
    );
}

const RATES: [f64; 3] = [0.3, -0.2, 0.5];

/// Resumes a checkpoint holding a rotating body and steps it for one second.
///
/// `Simulation` has identity inertia, so its gyroscopic term is always zero.
fn resumed_rotation() -> RigidBody6Dof {
    let scenario = Scenario::from_toml(
        r#"
seed = 42
start_time = { value = 2, unit = "s" }
time_step = { value = 100, unit = "ms" }
sensors = [{ id = "imu", period = { value = 100, unit = "ms" } }]
"#,
    )
    .unwrap();
    let mut simulation = Simulation::free_fall(&scenario).unwrap();
    simulation.body.omega_b = RATES;
    let adapter = ControllerAdapter::<()>::new(0);
    let checkpoint = save_checkpoint(&scenario, &simulation, (), (), (), &adapter).unwrap();
    let mut restored = restore_checkpoint(checkpoint).unwrap().simulation;
    for _ in 0..10 {
        restored.step().unwrap();
    }
    restored.body
}

/// Steps a body with unequal inertia once, so that the gyroscopic term acts.
fn unequal_inertia_step() -> RigidBody6Dof {
    let inertia = [[1.0, 0.0, 0.0], [0.0, 2.0, 0.0], [0.0, 0.0, 3.0]];
    let mass = MassProperties::new(1.0, inertia).unwrap();
    let mut body = RigidBody6Dof {
        pos_ned: [0.0; 3],
        vel_b: [0.0; 3],
        quat_nb: [1.0, 0.0, 0.0, 0.0],
        omega_b: [1.0; 3],
    };
    let mut clock = SimClock {
        tick: 0,
        time_ns: 0,
        dt_ns: 100_000_000,
    };
    let wrench = Wrench {
        force_b: [0.0; 3],
        torque_b: [0.0; 3],
    };
    body.step(&mut clock, &mass, wrench, [0.0; 3]).unwrap();
    body
}

/// Guards the rotational recording against a broken model.
#[test]
fn rotation_matches_the_equations_of_motion() {
    // Equal inertia: the rates stay fixed and the attitude turns about them.
    let body = resumed_rotation();
    assert_eq!(body.omega_b, RATES);
    let speed = RATES.iter().map(|rate| rate * rate).sum::<f64>().sqrt();
    let (sin, cos) = (speed / 2.0).sin_cos();
    let [x, y, z] = RATES.map(|rate| sin * rate / speed);
    for (actual, expected) in body.quat_nb.into_iter().zip([cos, x, y, z]) {
        assert!((actual - expected).abs() <= 1e-7, "{actual} != {expected}");
    }
    // Free fall: rotation changes neither the path nor the velocity in NED.
    for (actual, expected) in body.pos_ned.into_iter().zip([0.0, 0.0, 4.905]) {
        assert!((actual - expected).abs() <= 1e-5, "{actual} != {expected}");
    }
    let fall = ned_to_body(body.quat_nb, [0.0, 0.0, 9.81]).unwrap();
    for (actual, expected) in body.vel_b.into_iter().zip(fall) {
        assert!((actual - expected).abs() <= 1e-4, "{actual} != {expected}");
    }
    // Unequal inertia: Euler's equations give initial rates of change [-1, 1, -1/3].
    let omega = unequal_inertia_step().omega_b;
    for (actual, expected) in omega.into_iter().zip([0.9, 1.1, 1.0 - 0.1 / 3.0]) {
        assert!((actual - expected).abs() <= 0.02, "{actual} != {expected}");
    }
}

/// Bits of `quat_nb` and `omega_b`.
type Rotation = [u64; 7];

/// Rotation per model revision: the resumed checkpoint, then the unequal
/// inertia step. Append an entry for a new revision; never edit one.
#[rustfmt::skip]
const ROTATION_REFERENCE: &[(u32, [Rotation; 2])] = &[(1, [
    [0x3fee_7df3_67ab_0f16, 0x3fc2_e5be_aacd_8999, 0xbfb9_3253_8e67_6220, 0x3fcf_7ee8_7201_3aaa,
        0x3fd3_3333_3333_3333, 0xbfc9_9999_9999_999a, 0x3fe0_0000_0000_0000],
    [0x3fef_e1a7_13c2_924d, 0x3fa8_3c98_27e1_ff0b, 0x3faa_c671_7260_3257, 0x3fa9_2f78_972f_1a92,
        0x3fec_b420_e566_6a05, 0x3ff1_7e5b_7378_f41a, 0x3fee_f0b4_71ef_1b6c],
])];

#[test]
fn rotation_changes_only_with_a_new_model_revision() {
    let (revision, expected) = ROTATION_REFERENCE.last().unwrap();
    assert_eq!(
        *revision, CHECKPOINT_MODEL_REVISION,
        "append the rotation of the new model revision to ROTATION_REFERENCE"
    );
    let actual = [resumed_rotation(), unequal_inertia_step()].map(|body| {
        let [w, x, y, z] = body.quat_nb.map(f64::to_bits);
        let [p, q, r] = body.omega_b.map(f64::to_bits);
        [w, x, y, z, p, q, r]
    });
    assert_eq!(
        actual, *expected,
        "rotation changed: raise CHECKPOINT_MODEL_REVISION and append an entry: {actual:#018x?}"
    );
}

/// `pos_ned` then `vel_b` of the resumed checkpoint per model revision. Append
/// an entry for a new revision; never edit one.
#[rustfmt::skip]
const TRANSLATION_UNDER_ROTATION_REFERENCE: &[(u32, [u64; 6])] = &[(1, [
    0x3ec9_14c2_6348_51a6, 0x3ec9_b241_7ddc_baf8, 0x4013_9eb8_2bc2_4b3c,
    0x4004_6c2f_1f28_d306, 0x4002_4796_ba8e_3ac0, 0x4022_6273_864d_3825,
])];

#[test]
fn translation_under_rotation_changes_only_with_a_new_model_revision() {
    let (revision, expected) = TRANSLATION_UNDER_ROTATION_REFERENCE.last().unwrap();
    assert_eq!(
        *revision, CHECKPOINT_MODEL_REVISION,
        "append the translation of the new model revision to TRANSLATION_UNDER_ROTATION_REFERENCE"
    );
    let body = resumed_rotation();
    let [n, e, d] = body.pos_ned.map(f64::to_bits);
    let [u, v, w] = body.vel_b.map(f64::to_bits);
    let actual = [n, e, d, u, v, w];
    assert_eq!(
        actual, *expected,
        "translation changed: raise CHECKPOINT_MODEL_REVISION and append an entry: {actual:#018x?}"
    );
}
