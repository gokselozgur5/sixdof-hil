use sixdof_dynamics::SimClock;
use sixdof_faults::{ObservationRule, SensorFault, SensorReplay, TickInterval, TimedReading};
use sixdof_sensors::ImuBiasWalk;

const SEED: u64 = 7;
const INTERVAL_NS: u64 = 10;
const HORIZON: u64 = 6;
const FREEZE_START: u64 = 2;
const FREEZE_END: u64 = 5;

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

fn freeze_rules() -> [ObservationRule<SensorFault>; 1] {
    [ObservationRule {
        interval: TickInterval::new(FREEZE_START, FREEZE_END).unwrap(),
        replacement: SensorFault::Freeze,
    }]
}

fn replay_hidden(rules: &[ObservationRule<SensorFault>]) -> (Vec<f64>, Vec<TimedReading>) {
    let mut walk = new_walk();
    let mut replay = SensorReplay::new(rules);
    let mut hidden = Vec::new();
    let mut observed = Vec::new();
    for tick in 0..HORIZON {
        let value = hidden_gyro_x(&mut walk);
        hidden.push(value);
        observed.push(replay.observe(clock(tick), value).unwrap().unwrap());
    }
    (hidden, observed)
}

fn expected_frozen(hidden: &[f64]) -> Vec<TimedReading> {
    let held = hidden[(FREEZE_START - 1) as usize];
    (0..HORIZON)
        .map(|tick| {
            if (FREEZE_START..FREEZE_END).contains(&tick) {
                TimedReading {
                    value: held,
                    clock: clock(FREEZE_START - 1),
                }
            } else {
                TimedReading {
                    value: hidden[tick as usize],
                    clock: clock(tick),
                }
            }
        })
        .collect()
}

fn first_mismatch(actual: &[TimedReading], expected: &[TimedReading]) -> Option<usize> {
    actual.iter().zip(expected).position(|(left, right)| {
        left.value.to_bits() != right.value.to_bits() || left.clock != right.clock
    })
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

#[test]
fn frozen_stream_matches_unobstructed_sensor_outside_the_hold() {
    let hidden = unobstructed_hidden();
    let (open_hidden, open) = replay_hidden(&[]);
    let (frozen_hidden, frozen) = replay_hidden(&freeze_rules());
    assert_eq!(open_hidden, hidden);
    assert_eq!(frozen_hidden, hidden);
    let held = hidden[(FREEZE_START - 1) as usize];
    for tick in 0..HORIZON {
        let index = tick as usize;
        assert_eq!(open[index].value.to_bits(), hidden[index].to_bits());
        assert_eq!(open[index].clock, clock(tick));
        if (FREEZE_START..FREEZE_END).contains(&tick) {
            assert_eq!(frozen[index].value.to_bits(), held.to_bits());
            assert_eq!(frozen[index].clock, clock(FREEZE_START - 1));
            assert_ne!(frozen[index].value.to_bits(), hidden[index].to_bits());
        } else {
            assert_eq!(frozen[index].value.to_bits(), open[index].value.to_bits());
            assert_eq!(frozen[index].clock, open[index].clock);
        }
    }
}

#[test]
fn first_fresh_sample_after_release_matches_uninterrupted_hidden_state() {
    let hidden = unobstructed_hidden();
    let (frozen_hidden, frozen) = replay_hidden(&freeze_rules());
    let last_held = frozen[(FREEZE_END - 1) as usize];
    let fresh = frozen[FREEZE_END as usize];
    assert_eq!(frozen_hidden, hidden);
    assert_eq!(
        last_held.value.to_bits(),
        hidden[(FREEZE_START - 1) as usize].to_bits()
    );
    assert_eq!(last_held.clock, clock(FREEZE_START - 1));
    assert_eq!(fresh.value.to_bits(), hidden[FREEZE_END as usize].to_bits());
    assert_eq!(fresh.clock, clock(FREEZE_END));
    assert_ne!(fresh.value.to_bits(), last_held.value.to_bits());
    assert_ne!(
        fresh.value.to_bits(),
        hidden[FREEZE_START as usize].to_bits()
    );
}

#[test]
fn frozen_restore_keeps_the_smallest_mismatch() {
    let hidden = unobstructed_hidden();
    let (_, frozen) = replay_hidden(&freeze_rules());
    let expected = expected_frozen(&hidden);
    assert_eq!(first_mismatch(&frozen, &expected), None);

    let mut changed = expected.clone();
    changed[5].value += 1.0;
    assert_eq!(first_mismatch(&frozen, &changed), Some(5));
    changed[0].value += 1.0;
    assert_eq!(first_mismatch(&frozen, &changed), Some(0));
}
