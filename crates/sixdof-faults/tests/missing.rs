use sixdof_dynamics::SimClock;
use sixdof_faults::{
    NavigationReplay, ObservationRule, ReplayGap, ReplayObservation, TickInterval,
};
use sixdof_sensors::{PvtObservation, PvtSample};

fn clock(tick: u64) -> SimClock {
    SimClock {
        tick,
        time_ns: tick.saturating_mul(10),
        dt_ns: 10,
    }
}

fn recording() -> [PvtObservation; 5] {
    std::array::from_fn(|index| PvtObservation {
        sample: PvtSample {
            position_ned: [index as f64, 2.0, -3.0],
            velocity_ned: [-0.0, index as f64, 4.0],
        },
        measurement_ns: 10 * index as u64 + 1,
        deadline_ns: 10 * index as u64 + 3,
        delivery_ns: 10 * index as u64 + 10,
    })
}

#[test]
fn hides_only_the_scripted_recorded_interval() {
    use ReplayObservation::{Fresh, Unavailable};

    let source = recording();
    let rules = [ObservationRule {
        interval: TickInterval::new(2, 4).unwrap(),
        replacement: ReplayGap::Unavailable,
    }];
    let mut replay = NavigationReplay::new(&rules);
    let expected = [
        Fresh(source[0]),
        Unavailable,
        Unavailable,
        Fresh(source[3]),
        Fresh(source[4]),
    ];
    for (index, (record, expected)) in source.iter().zip(expected).enumerate() {
        assert_eq!(
            replay.observe(clock(index as u64 + 1), Some(record)),
            Ok(expected)
        );
    }
}

fn truth_bytes(source: &[PvtObservation]) -> Vec<u8> {
    let mut bytes = Vec::new();
    for record in source {
        for time in [
            record.measurement_ns,
            record.deadline_ns,
            record.delivery_ns,
        ] {
            bytes.extend(time.to_le_bytes());
        }
        for component in record
            .sample
            .position_ned
            .into_iter()
            .chain(record.sample.velocity_ned)
        {
            bytes.extend(component.to_le_bytes());
        }
    }
    bytes
}

#[test]
fn holds_the_last_fresh_record_and_recovers_without_changing_truth() {
    use ReplayObservation::{Fresh, Stale, Unavailable};

    let source = recording();
    let before = truth_bytes(&source);
    let rules = [ObservationRule {
        interval: TickInterval::new(3, 5).unwrap(),
        replacement: ReplayGap::HoldLast,
    }];
    let mut replay = NavigationReplay::new(&rules);
    for (tick, record, expected) in [
        (1, Some(&source[0]), Fresh(source[0])),
        (2, None, Unavailable),
        (3, Some(&source[2]), Stale(source[0])),
        (4, None, Stale(source[0])),
        (5, Some(&source[4]), Fresh(source[4])),
    ] {
        assert_eq!(replay.observe(clock(tick), record), Ok(expected));
    }
    assert_eq!(truth_bytes(&source), before);
}
