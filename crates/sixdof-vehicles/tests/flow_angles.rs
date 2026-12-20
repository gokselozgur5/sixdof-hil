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

fn reconstruct_wind(vel_b: [f64; 3], wind_ned: [f64; 3]) {
    let sample = air_data(&state(vel_b), wind_ned, sea_level()).unwrap();
    let expected = [
        vel_b[0] - wind_ned[0],
        vel_b[1] - wind_ned[1],
        vel_b[2] - wind_ned[2],
    ];
    close_vec(sample.velocity_b, expected);
    close_vec(
        reconstruct(sample.speed_mps, sample.alpha_rad, sample.beta_rad),
        expected,
    );
}

#[test]
fn forward_axis_sweep_reconstructs_both_sides() {
    let vel_b = [20.0, 0.0, 0.0];
    for offset in [-2.0, -1e-9, 1e-9, 2.0] {
        reconstruct_wind(vel_b, [0.0, 0.0, offset]);
        reconstruct_wind(vel_b, [0.0, offset, 0.0]);
    }
}

#[test]
fn lateral_axis_sweep_reconstructs_both_sides() {
    for sign in [1.0, -1.0] {
        let vel_b = [0.0, sign * 20.0, 0.0];
        for offset in [-2.0, -1e-9, 1e-9, 2.0] {
            reconstruct_wind(vel_b, [offset, 0.0, 0.0]);
            reconstruct_wind(vel_b, [0.0, 0.0, offset]);
        }
    }
}

#[test]
fn zero_speed_direction_is_undefined() {
    for wind_ned in [[0.0; 3], [4.0, -3.0, 2.0]] {
        let sample = air_data(&state(wind_ned), wind_ned, sea_level()).unwrap();
        assert_eq!(sample.speed_mps, 0.0);
        close_vec(sample.velocity_b, [0.0; 3]);
        close_vec(
            reconstruct(sample.speed_mps, sample.alpha_rad, sample.beta_rad),
            [0.0; 3],
        );
        assert!(sample.alpha_rad.is_finite() && sample.beta_rad.is_finite());
        // Direction is undefined at rest, so only the zero vector is reconstructed.
    }
}

#[test]
fn quadrant_diagonals_reconstruct_the_relative_vector() {
    for (u, v, w) in [
        (8.0, 3.0, 5.0),
        (-8.0, 3.0, 5.0),
        (-8.0, -3.0, -5.0),
        (8.0, -3.0, -5.0),
        (8.0, 3.0, -5.0),
        (-8.0, -3.0, 5.0),
    ] {
        reconstruct_wind([u, v, w], [1.0, -0.5, 0.25]);
    }
}

fn sample_body(vel_b: [f64; 3]) -> sixdof_vehicles::AirData {
    air_data(&state(vel_b), [0.0; 3], sea_level()).unwrap()
}

#[test]
fn quadrant_boundary_avoids_a_spurious_sign_jump() {
    let step = 1e-9;
    let below = sample_body([10.0, 0.0, -step]);
    let above = sample_body([10.0, 0.0, step]);
    assert!(below.alpha_rad < 0.0 && above.alpha_rad > 0.0);
    assert!((above.alpha_rad - below.alpha_rad).abs() < 1e-8);
    close_vec(
        reconstruct(below.speed_mps, below.alpha_rad, below.beta_rad),
        below.velocity_b,
    );
    close_vec(
        reconstruct(above.speed_mps, above.alpha_rad, above.beta_rad),
        above.velocity_b,
    );

    let left = sample_body([10.0, -step, 0.0]);
    let right = sample_body([10.0, step, 0.0]);
    assert!(left.beta_rad < 0.0 && right.beta_rad > 0.0);
    assert!((right.beta_rad - left.beta_rad).abs() < 1e-8);

    let cut_pos = sample_body([-10.0, 0.0, step]);
    let cut_neg = sample_body([-10.0, 0.0, -step]);
    let recon_pos = reconstruct(cut_pos.speed_mps, cut_pos.alpha_rad, cut_pos.beta_rad);
    let recon_neg = reconstruct(cut_neg.speed_mps, cut_neg.alpha_rad, cut_neg.beta_rad);
    close_vec(recon_pos, cut_pos.velocity_b);
    close_vec(recon_neg, cut_neg.velocity_b);
    close_vec(recon_pos, [recon_neg[0], recon_neg[1], -recon_neg[2]]);
}
