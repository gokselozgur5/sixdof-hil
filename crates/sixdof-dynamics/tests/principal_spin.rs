use sixdof_dynamics::{MassProperties, RigidBody6Dof, SimClock, Wrench};

#[test]
fn torque_free_principal_spin_tracks_analytic_orientation() {
    const STEPS: u64 = 100_000;
    const DT_NS: u64 = 10_000_000;
    let mass =
        MassProperties::new(1.0, [[2.0, 0.0, 0.0], [0.0, 3.0, 0.0], [0.0, 0.0, 4.0]]).unwrap();
    let mut state = RigidBody6Dof {
        pos_ned: [0.0; 3],
        vel_b: [0.0; 3],
        quat_nb: [1.0, 0.0, 0.0, 0.0],
        omega_b: [0.0, 0.0, 2.0],
    };
    let mut clock = SimClock {
        tick: 0,
        time_ns: 0,
        dt_ns: DT_NS,
    };
    let wrench = Wrench {
        force_b: [0.0; 3],
        torque_b: [0.0; 3],
    };

    let mut maxima = [0.0_f64; 3];
    for tick in 1..=STEPS {
        state.step(&mut clock, &mass, wrench, [0.0; 3]).unwrap();
        // At 2 rad/s the reference half-angle equals elapsed seconds.
        let (s, c) = ((tick * DT_NS) as f64 * 1e-9).sin_cos();
        let [w, x, y, z] = state.quat_nb;
        // The reference conjugate preserves the transverse vector norm.
        let phase = 2.0 * x.hypot(y).hypot(c * z - s * w).atan2((c * w + s * z).abs());
        let norm = w.hypot(x).hypot(y).hypot(z);
        let [wx, wy, wz] = state.omega_b;
        let energy = wx * wx + 1.5 * wy * wy + 2.0 * wz * wz;
        let errors = [phase, (norm - 1.0).abs(), (energy / 8.0 - 1.0).abs()];
        for (maximum, error) in maxima.iter_mut().zip(errors) {
            assert!(error.is_finite(), "non-finite spin error at tick {tick}");
            *maximum = maximum.max(error);
        }
    }

    let [phase, norm, energy] = maxima;
    eprintln!("Peak angular phase error: {phase:e} rad");
    eprintln!("Peak quaternion norm drift: {norm:e}");
    eprintln!("Peak relative rotational energy drift: {energy:e}");
    // RK4 accumulates about 2 * STEPS * 0.01^5 / 120 = 1.67e-7 rad of phase lag.
    assert!(phase < 2e-7 && norm < 1e-12 && energy < 1e-12);
}
