use sixdof_dynamics::{MassProperties, RigidBody6Dof, SimClock, Wrench};

const FINAL_TIME_NS: u64 = 1_000_000_000;
const TIMESTEPS_NS: [u64; 3] = [250_000_000, 125_000_000, 62_500_000];
const ERROR_FLOOR: f64 = 1e-12;

fn check_order(method: &str, position: impl Fn(u64) -> [f64; 3], expected: f64) {
    // Integrate the NED acceleration [cos(t), sin(t), 0] from rest to one second.
    let reference = [1.0 - 1.0_f64.cos(), 1.0 - 1.0_f64.sin(), 0.0];
    let mut previous: Option<(u64, f64)> = None;
    for dt_ns in TIMESTEPS_NS {
        let [north, east, down] = position(dt_ns);
        let error = (north - reference[0])
            .hypot(east - reference[1])
            .hypot(down);
        eprintln!("{method}: dt={dt_ns} ns, final position error={error:e} m");
        assert!(
            error.is_finite() && error > ERROR_FLOOR,
            "{method}: unusable error {error:e} at dt={dt_ns} ns, position={:?}",
            [north, east, down]
        );
        if let Some((coarse_dt_ns, coarse_error)) = previous {
            let order = (coarse_error / error).log2();
            eprintln!("{method}: dt={coarse_dt_ns} -> {dt_ns} ns, order={order:.4}");
            assert!(
                (order - expected).abs() <= 0.25,
                "{method}: order {order:.4}, expected {expected} at dt={coarse_dt_ns} -> {dt_ns} ns"
            );
        }
        previous = Some((dt_ns, error));
    }
}

#[test]
fn forward_euler_is_first_order() {
    check_order(
        "Forward Euler",
        |dt_ns| {
            let dt = dt_ns as f64 * 1e-9;
            let (mut north, mut east, mut vn, mut ve) = (0.0, 0.0, 0.0, 0.0);
            for tick in 0..FINAL_TIME_NS / dt_ns {
                let t = (tick * dt_ns) as f64 * 1e-9;
                north += dt * vn;
                east += dt * ve;
                vn += dt * t.cos();
                ve += dt * t.sin();
            }
            [north, east, 0.0]
        },
        1.0,
    );
}

#[test]
fn rk4_is_fourth_order_under_rotating_force() {
    let mass = MassProperties::new(1.0, [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
        .expect("valid unit mass and inertia");
    let wrench = Wrench {
        force_b: [1.0, 0.0, 0.0],
        torque_b: [0.0; 3],
    };
    // Unit yaw rate rotates the forward force through one radian in one second.
    check_order(
        "RK4",
        |dt_ns| {
            let mut body = RigidBody6Dof {
                pos_ned: [0.0; 3],
                vel_b: [0.0; 3],
                quat_nb: [1.0, 0.0, 0.0, 0.0],
                omega_b: [0.0, 0.0, 1.0],
            };
            let mut clock = SimClock {
                tick: 0,
                time_ns: 0,
                dt_ns,
            };
            for tick in 0..FINAL_TIME_NS / dt_ns {
                body.step(&mut clock, &mass, wrench, [0.0; 3])
                    .unwrap_or_else(|error| {
                        panic!("RK4 step failed at dt={dt_ns} ns, starting tick={tick}: {error:?}")
                    });
            }
            assert_eq!(clock.time_ns, FINAL_TIME_NS, "RK4 at dt={dt_ns} ns");
            body.pos_ned
        },
        4.0,
    );
}

#[test]
#[should_panic(expected = "Zero error: unusable error")]
fn order_estimator_rejects_zero_error() {
    check_order(
        "Zero error",
        |_| [1.0 - 1.0_f64.cos(), 1.0 - 1.0_f64.sin(), 0.0],
        4.0,
    );
}

#[test]
#[should_panic(expected = "Non-finite error: unusable error")]
fn order_estimator_rejects_non_finite_error() {
    check_order("Non-finite error", |_| [f64::NAN, 0.0, 0.0], 4.0);
}
