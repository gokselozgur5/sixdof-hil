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
