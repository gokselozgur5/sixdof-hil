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
