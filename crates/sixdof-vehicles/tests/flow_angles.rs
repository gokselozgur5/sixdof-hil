use sixdof_dynamics::RigidBody6Dof;
use sixdof_env::{isa_atmosphere, IsaAtmosphere};
use sixdof_vehicles::air_data;

const IDENTITY: [f64; 4] = [1.0, 0.0, 0.0, 0.0];
const TOL: f64 = 1e-12;

fn state(vel_b: [f64; 3]) -> RigidBody6Dof {
    RigidBody6Dof {
        pos_ned: [0.0; 3],
        vel_b,
        quat_nb: IDENTITY,
        omega_b: [0.0; 3],
    }
}

fn sea_level() -> IsaAtmosphere {
    isa_atmosphere(0.0).unwrap().unwrap()
}

fn reconstruct(speed: f64, alpha: f64, beta: f64) -> [f64; 3] {
    let (sin_alpha, cos_alpha) = alpha.sin_cos();
    let (sin_beta, cos_beta) = beta.sin_cos();
    [
        speed * cos_alpha * cos_beta,
        speed * sin_beta,
        speed * sin_alpha * cos_beta,
    ]
}

fn close_vec(actual: [f64; 3], expected: [f64; 3]) {
    for (left, right) in actual.into_iter().zip(expected) {
        assert!((left - right).abs() < TOL, "{actual:?} vs {expected:?}");
    }
}

#[test]
fn forward_flow_reconstructs_the_relative_vector() {
    let sample = air_data(&state([12.0, 0.0, 0.0]), [2.0, 0.0, 0.0], sea_level()).unwrap();
    let expected = [10.0, 0.0, 0.0];
    close_vec(sample.velocity_b, expected);
    close_vec(
        reconstruct(sample.speed_mps, sample.alpha_rad, sample.beta_rad),
        expected,
    );
}
