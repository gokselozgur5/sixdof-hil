use sixdof_dynamics::RigidBody6Dof;
use sixdof_env::IsaAtmosphere;
use sixdof_vehicles::{wing_load, WingCoefficients, WingReference, WingTable};
use std::f64::consts::FRAC_PI_2;

fn wrench(area_m2: f64, span_m: f64, chord_m: f64) -> ([f64; 3], [f64; 3]) {
    let grid = [-1.0, 0.0, 1.0].map(|a| {
        [-1.0, 0.0, 1.0].map(|b| WingCoefficients {
            force_b: [-1.0, 2.0 * b, -4.0 * a],
            moment_b: [6.0 * b, -8.0 * a, 10.0 * a * b],
        })
    });
    let table = WingTable::new([FRAC_PI_2; 2], grid).unwrap();
    let state = RigidBody6Dof {
        pos_ned: [0.0; 3],
        vel_b: [3.0, 18.0_f64.sqrt(), 3.0],
        quat_nb: [1.0, 0.0, 0.0, 0.0],
        omega_b: [0.0; 3],
    };
    let air = IsaAtmosphere {
        temperature_k: 300.0,
        pressure_pa: (8314.32 / 28.9644) * 300.0,
    };
    let reference = WingReference {
        area_m2,
        span_m,
        chord_m,
        offset_b: [0.0; 3],
    };
    let (_, load) = wing_load(&state, [0.0; 3], air, &table, reference).unwrap();
    (load.force_b, load.torque_b)
}

#[test]
fn scales_area_independently_at_fixed_dimensionless_conditions() {
    let (f0, m0) = wrench(2.0, 4.0, 0.5);
    let (f1, m1) = wrench(4.0, 4.0, 0.5);
    for (actual, expected) in f0.into_iter().zip([-36.0, 36.0, -72.0]) {
        assert!((actual - expected).abs() < 1e-10);
    }
    for i in 0..3 {
        assert!((f1[i] / f0[i] - 2.0).abs() < 1e-10);
        assert!((m1[i] / m0[i] - 2.0).abs() < 1e-10);
    }
    for (actual, expected) in m0.into_iter().zip([432.0, -72.0, 360.0]) {
        assert!((actual - expected).abs() < 1e-10);
    }
}

#[test]
fn scales_length_independently_at_fixed_dimensionless_conditions() {
    let (f0, m0) = wrench(2.0, 4.0, 0.5);
    let (f_span, m_span) = wrench(2.0, 8.0, 0.5);
    let (f_chord, m_chord) = wrench(2.0, 4.0, 1.0);
    assert_eq!(f_span, f0);
    assert_eq!(f_chord, f0);
    for (actual, expected) in m_span.into_iter().zip([864.0, -72.0, 720.0]) {
        assert!((actual - expected).abs() < 1e-10);
    }
    for (actual, expected) in m_chord.into_iter().zip([432.0, -144.0, 360.0]) {
        assert!((actual - expected).abs() < 1e-10);
    }
    assert!((m_span[0] / m0[0] - 2.0).abs() < 1e-10);
    assert!((m_span[2] / m0[2] - 2.0).abs() < 1e-10);
    assert!((m_chord[1] / m0[1] - 2.0).abs() < 1e-10);
    assert!((m_span[1] / m0[1] - 1.0).abs() < 1e-10);
    assert!((m_chord[0] / m0[0] - 1.0).abs() < 1e-10);
    assert!((m_chord[2] / m0[2] - 1.0).abs() < 1e-10);
}
