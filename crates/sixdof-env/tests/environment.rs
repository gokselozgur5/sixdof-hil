#![forbid(unsafe_code)]

use allocation_counter::measure;
use sixdof_dynamics::Wrench;
use sixdof_env::{
    air_density, isa_atmosphere, sum_body_wrench, ActuatorLag, AppliedLoad, DrydenGust,
};
use std::hint::black_box;

#[test]
fn counter_detects_a_transient_allocation() {
    measure(|| {});
    let counts = measure(|| {
        let allocation = Box::new(black_box([0_u8; 64]));
        drop(black_box(allocation));
    });

    assert!(counts.count_total > 0, "{counts:?}");
    assert!(counts.bytes_total >= 64, "{counts:?}");
    assert_eq!((counts.count_current, counts.bytes_current), (0, 0));
}

const DT_NS: u64 = 10_000_000;

struct Trace {
    gust: DrydenGust,
    actuator: ActuatorLag,
}

impl Trace {
    fn new(seed: u64) -> Self {
        Self {
            gust: DrydenGust::new(DT_NS, 35.0, [100.0, 80.0, 50.0], [1.0, 0.8, 0.5], seed).unwrap(),
            actuator: ActuatorLag::new(0.0, [-1.0, 1.0], 3.0, 0.2).unwrap(),
        }
    }

    fn step(&mut self, tick: usize) -> Wrench {
        let altitude = 500.0 + (tick % 1000) as f64 * 0.05;
        let density = air_density(isa_atmosphere(altitude).unwrap().unwrap()).unwrap();
        let gust = self.gust.step(DT_NS).unwrap();
        let command = if tick % 200 < 100 { 0.6 } else { -0.4 };
        let position = self.actuator.step(command, DT_NS).unwrap();
        let pressure = 0.5 * density * (35.0 - gust[0]).powi(2);

        sum_body_wrench(&[AppliedLoad {
            offset_b: [0.0, 0.5, 0.0],
            force_b: [-0.02 * pressure, gust[1], position * pressure + gust[2]],
            torque_b: [0.0; 3],
        }])
        .unwrap()
    }
}

#[test]
fn seeded_environment_replays_wrench_bits() {
    let [mut first, mut repeat] = [17; 2].map(Trace::new);
    let bits = |wrench: Wrench| [wrench.force_b, wrench.torque_b].map(|v| v.map(f64::to_bits));

    for tick in 0..1024 {
        assert_eq!(
            bits(repeat.step(tick)),
            bits(first.step(tick)),
            "wrench at tick {tick}"
        );
    }
}

#[test]
fn changing_gust_seed_changes_the_wrench() {
    let [mut first, mut second] = [17, 18].map(Trace::new);
    assert!(
        (0..1024).any(|tick| first.step(tick) != second.step(tick)),
        "seeds 17 and 18 yielded identical wrenches for 1024 ticks"
    );
}

#[test]
fn steady_state_environment_ticks_do_not_allocate() {
    const WARMUP: usize = 128;
    const SAMPLES: usize = 10_000;

    let mut trace = Trace::new(black_box(17));
    measure(|| {
        for tick in 0..WARMUP {
            black_box(trace.step(tick));
        }
    });

    // Measure 10,000 consecutive ticks (100 simulated seconds) after warmup.
    let counts = measure(|| {
        for tick in WARMUP..WARMUP + SAMPLES {
            black_box(trace.step(tick));
        }
    });

    assert_eq!(
        (counts.count_total, counts.bytes_total),
        (0, 0),
        "{SAMPLES} ticks after {WARMUP} warmup ticks: {counts:?}"
    );
}

#[test]
fn calm_air_first_tick_matches_analytical_wrench() {
    let mut trace = Trace {
        gust: DrydenGust::new(DT_NS, 35.0, [100.0, 80.0, 50.0], [0.0; 3], 17).unwrap(),
        actuator: ActuatorLag::new(0.0, [-1.0, 1.0], 3.0, 0.2).unwrap(),
    };
    let actual = trace.step(0);

    // ISA density at 500 m is approximately 1.16727 kg/m³.
    // The first command is 0.6 and its response stays below the slew limit.
    let pressure = 0.5 * 1.16727 * 35.0_f64.powi(2);
    let position = 0.6 * (1.0 - (-0.01_f64 / 0.2).exp());
    let force = [-0.02 * pressure, 0.0, position * pressure];
    let torque = [0.5 * force[2], 0.0, -0.5 * force[0]];
    for (quantity, measured, expected) in [
        ("force", actual.force_b, force),
        ("torque", actual.torque_b, torque),
    ] {
        for (axis, (measured, expected)) in measured.into_iter().zip(expected).enumerate() {
            assert!(
                (measured - expected).abs() < 1e-3,
                "{quantity} axis {axis} at tick 0: expected {expected}, got {measured}"
            );
        }
    }
}
