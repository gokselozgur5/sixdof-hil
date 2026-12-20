use sixdof_dynamics::SimClock;
use sixdof_sensors::ImuBiasWalk;

const SEED: u64 = 7;
const INTERVAL_NS: u64 = 10;
const HORIZON: u64 = 6;

fn clock(tick: u64) -> SimClock {
    SimClock {
        tick,
        time_ns: 100 + tick * INTERVAL_NS,
        dt_ns: INTERVAL_NS,
    }
}

fn new_walk() -> ImuBiasWalk {
    ImuBiasWalk::new(SEED, [1.0, 0.0, 0.0], [0.0; 3]).unwrap()
}

fn hidden_gyro_x(walk: &mut ImuBiasWalk) -> f64 {
    walk.sample(INTERVAL_NS).unwrap().angular_rate_b[0]
}

fn unobstructed_hidden() -> Vec<f64> {
    let mut walk = new_walk();
    (0..HORIZON).map(|_| hidden_gyro_x(&mut walk)).collect()
}

#[test]
fn unobstructed_walk_keeps_a_changing_hidden_trace() {
    let hidden = unobstructed_hidden();
    assert_eq!(hidden.len(), HORIZON as usize);
    assert_eq!(clock(0).dt_ns, INTERVAL_NS);
    for pair in hidden.windows(2) {
        assert_ne!(pair[0].to_bits(), pair[1].to_bits());
    }
}
