#![forbid(unsafe_code)]

use allocation_counter::measure;
use sixdof_dynamics::{MassProperties, RigidBody6Dof, SimClock, Wrench};
use std::hint::black_box;

#[test]
fn counter_detects_a_transient_allocation() {
    let counts = measure(|| {
        let data = Box::new(black_box([1_u8; 64]));
        drop(black_box(data));
    });

    assert!(counts.count_total > 0, "{counts:?}");
    assert!(counts.bytes_total >= 64, "{counts:?}");
    assert_eq!((counts.count_current, counts.bytes_current), (0, 0));
}

#[test]
fn coupled_rk4_steps_do_not_allocate_after_warmup() {
    // Reference configuration for verification is aarch64-apple-darwin with rustc 1.100.0.
    const WARMUP: u64 = 128;
    const SAMPLES: u64 = 10_000;
    const DT_NS: u64 = 1_000_000;

    let mass =
        MassProperties::new(2.0, [[2.0, 0.0, 0.0], [0.0, 3.0, 0.0], [0.0, 0.0, 4.0]]).unwrap();
    let mut state = RigidBody6Dof {
        pos_ned: [0.0; 3],
        vel_b: [1.0, -0.5, 0.25],
        quat_nb: [1.0, 0.0, 0.0, 0.0],
        omega_b: [0.7, -0.4, 1.2],
    };
    let mut clock = SimClock {
        tick: 0,
        time_ns: 0,
        dt_ns: DT_NS,
    };
    let wrench = black_box(Wrench {
        force_b: [2.0, 1.0, -0.5],
        torque_b: [0.5, -0.25, 0.75],
    });
    let gravity_ned = [0.0, 0.0, 9.81];
    let mut advance = |steps| {
        for _ in 0..steps {
            state.step(&mut clock, &mass, wrench, gravity_ned).unwrap();
        }
    };

    measure(|| advance(WARMUP));
    let counts = measure(|| advance(SAMPLES));
    black_box(state);
    assert_eq!(clock.tick, WARMUP + SAMPLES);
    assert_eq!(clock.time_ns, (WARMUP + SAMPLES) * DT_NS);
    assert_eq!(
        (counts.count_total, counts.bytes_total),
        (0, 0),
        "{counts:?}"
    );
    assert_eq!(
        (counts.count_current, counts.bytes_current),
        (0, 0),
        "{counts:?}"
    );
}
