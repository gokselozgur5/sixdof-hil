use sixdof_vehicles::{StallBlend, WingCoefficients, WingTable};

const INTERVAL: [f64; 2] = [0.25, 0.75];

fn table(scale: f64) -> WingTable {
    let grid = [-1.0, 0.0, 1.0].map(|a| {
        [-1.0, 0.0, 1.0].map(|b| WingCoefficients {
            force_b: [-scale, 2.0 * b * scale, -4.0 * a * scale],
            moment_b: [6.0 * b * scale, -8.0 * a * scale, 10.0 * a * b * scale],
        })
    });
    WingTable::new([1.0, 1.0], grid).unwrap()
}

#[test]
fn selects_exact_endpoints_and_interpolates_signed_coefficients() {
    let pre = table(1.0);
    let post = table(0.5);
    let midpoint = table(0.75);
    let blend = StallBlend::new(pre.clone(), post.clone(), INTERVAL).unwrap();
    for sign in [-1.0, 1.0] {
        for (magnitude, expected) in [
            (0.0, &pre),
            (INTERVAL[0], &pre),
            (0.5, &midpoint),
            (INTERVAL[1], &post),
            (1.0, &post),
        ] {
            let alpha = sign * magnitude;
            assert_eq!(blend.evaluate(alpha, 0.25), expected.evaluate(alpha, 0.25));
        }
    }
}

#[test]
fn forces_and_torques_are_continuous_across_all_four_boundaries() {
    use sixdof_dynamics::RigidBody6Dof;
    use sixdof_env::IsaAtmosphere;
    use sixdof_vehicles::{stalled_wing_load, WingReference};

    let blend = StallBlend::new(table(1.0), table(0.5), INTERVAL).unwrap();
    let atmosphere = IsaAtmosphere {
        temperature_k: 300.0,
        pressure_pa: (8314.32 / 28.9644) * 300.0,
    };
    let reference = WingReference {
        area_m2: 2.0,
        span_m: 4.0,
        chord_m: 0.5,
        offset_b: [1.0, 0.0, 0.0],
    };
    let load_at = |alpha: f64| {
        let (sin, cos) = alpha.sin_cos();
        let state = RigidBody6Dof {
            pos_ned: [0.0; 3],
            vel_b: [20.0 * cos, 5.0, 20.0 * sin],
            quat_nb: [1.0, 0.0, 0.0, 0.0],
            omega_b: [0.0; 3],
        };
        stalled_wing_load(&state, [0.0; 3], atmosphere, &blend, reference)
            .unwrap()
            .1
    };
    for sign in [-1.0, 1.0] {
        for magnitude in INTERVAL {
            let boundary = sign * magnitude;
            let center = load_at(boundary);
            assert!(center.torque_b.into_iter().all(|v| v.abs() > 1.0));
            for side in [-1.0, 1.0] {
                let near = load_at(boundary + side * 1e-8);
                for (actual, expected) in near
                    .force_b
                    .into_iter()
                    .chain(near.torque_b)
                    .zip(center.force_b.into_iter().chain(center.torque_b))
                {
                    assert!((actual - expected).abs() < 1e-3, "attack {boundary}");
                }
            }
        }
    }
}
