use sixdof_dynamics::{RigidBody6Dof, Wrench};
use sixdof_env::sum_body_wrench;
use sixdof_vehicles::{tilted_load, GearContact, TrimAxis, TrimReport};

const LEVEL: RigidBody6Dof = RigidBody6Dof {
    pos_ned: [0.0; 3],
    vel_b: [0.0; 3],
    quat_nb: [1.0, 0.0, 0.0, 0.0],
    omega_b: [0.0; 3],
};

fn reference_state() -> RigidBody6Dof {
    RigidBody6Dof {
        pos_ned: [0.0, 0.0, 0.125],
        ..LEVEL
    }
}

fn reference_wrench(state: &RigidBody6Dof) -> Wrench {
    let gear = GearContact::new([-1.0, 0.0, 0.0], 0.0, 320.0, 8.0).unwrap();
    let rotor = tilted_load([1.0, 0.0, 0.0], 40.0, 0.0).unwrap();
    let contact = gear.load(state).unwrap().unwrap();
    sum_body_wrench(&[rotor, contact]).unwrap()
}

#[test]
fn reference_fixture_reports_the_largest_residual_and_units() {
    let state = reference_state();
    let wrench = reference_wrench(&state);
    let report = TrimReport::evaluate(&state, 8.0, wrench, [0.0, 0.0, 10.0]).unwrap();
    let (axis, value, unit) = report.largest_component();
    let largest = value.abs();
    eprintln!(
        "reference residual {largest:e} {unit} on {axis:?}, force {:?} N, moment {:?} N m",
        report.force_n, report.moment_n_m
    );
    assert!(largest < 1e-6, "largest residual {largest:e} {unit}");
    assert_eq!(unit, axis.unit());
    assert!(matches!(
        (axis, unit),
        (TrimAxis::ForceX | TrimAxis::ForceY | TrimAxis::ForceZ, "N")
            | (
                TrimAxis::MomentX | TrimAxis::MomentY | TrimAxis::MomentZ,
                "N m"
            )
    ));
}

#[test]
fn compression_perturbation_identifies_force_z_and_pitch() {
    let gear = GearContact::new([-1.0, 0.0, 0.0], 0.0, 320.0, 8.0).unwrap();
    let rotor = tilted_load([1.0, 0.0, 0.0], 40.0, 0.0).unwrap();
    let reference = reference_state();
    let before = gear.load(&reference).unwrap();
    let mut state = reference;
    state.pos_ned[2] = 0.126;
    let contact = gear.load(&state).unwrap().unwrap();
    let wrench = sum_body_wrench(&[rotor, contact]).unwrap();
    let report = TrimReport::evaluate(&state, 8.0, wrench, [0.0, 0.0, 10.0]).unwrap();
    // One extra millimeter at 320 N/m is 0.32 N upward and -0.32 N m in pitch.
    let expected_force = [0.0, 0.0, -0.32];
    let expected_moment = [0.0, -0.32, 0.0];
    for (actual, expected) in report.force_n.into_iter().zip(expected_force) {
        assert!(
            (actual - expected).abs() < 1e-12,
            "force {actual} vs {expected}"
        );
    }
    for (actual, expected) in report.moment_n_m.into_iter().zip(expected_moment) {
        assert!(
            (actual - expected).abs() < 1e-12,
            "moment {actual} vs {expected}"
        );
    }
    let (axis, value, unit) = report.largest_component();
    eprintln!("perturbed residual {value:e} {unit} on {axis:?}");
    assert_eq!((axis, unit), (TrimAxis::MomentY, "N m"));
    assert!((value + 0.32).abs() < 1e-12);
    assert_eq!(gear.load(&reference).unwrap(), before);
}

#[test]
fn invalid_trim_inputs_are_rejected() {
    use sixdof_dynamics::SimError;
    use sixdof_vehicles::TrimReportError;

    let state = reference_state();
    let wrench = reference_wrench(&state);
    let gravity = [0.0, 0.0, 10.0];
    assert_eq!(
        TrimReport::evaluate(&state, 0.0, wrench, gravity),
        Err(TrimReportError::NonPositiveMass)
    );
    assert_eq!(
        TrimReport::evaluate(&state, f64::NAN, wrench, gravity),
        Err(TrimReportError::NonFiniteInput)
    );
    let mut bad = state;
    bad.quat_nb = [0.0; 4];
    assert_eq!(
        TrimReport::evaluate(&bad, 8.0, wrench, gravity),
        Err(TrimReportError::Dynamics(SimError::QuaternionDegenerate))
    );
}
