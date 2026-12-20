use sixdof_dynamics::SimClock;
use sixdof_faults::{
    AnnotationReplay, AuditKind, AuditRecord, NavigationReplay, ObservationRule, QualityChange,
    QualityReplay, ReplayAnnotation, ReplayGap, ReplayObservation, TickInterval,
};
use sixdof_sensors::{PvtObservation, PvtSample};

fn clock(tick: u64) -> SimClock {
    SimClock {
        tick,
        time_ns: tick.saturating_mul(10),
        dt_ns: 10,
    }
}

fn quality_series() -> [QualityChange; 3] {
    [
        QualityChange {
            tick: 1,
            quality: 45.0,
        },
        QualityChange {
            tick: 2,
            quality: 28.0,
        },
        QualityChange {
            tick: 6,
            quality: 45.0,
        },
    ]
}

fn outage_rules() -> [ObservationRule<ReplayGap>; 1] {
    [ObservationRule {
        interval: TickInterval::new(3, 6).unwrap(),
        replacement: ReplayGap::Unavailable,
    }]
}

fn recording() -> [PvtObservation; 8] {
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

fn markers() -> [ReplayAnnotation; 2] {
    [
        ReplayAnnotation {
            channel: 0,
            interval: TickInterval::new(2, 6).unwrap(),
        },
        ReplayAnnotation {
            channel: 1,
            interval: TickInterval::new(3, 6).unwrap(),
        },
    ]
}

fn record(tick: u64, channel: usize, kind: AuditKind) -> AuditRecord {
    AuditRecord {
        tick,
        channel,
        kind,
    }
}

fn expected_quality(tick: u64) -> Option<f64> {
    match tick {
        0 => None,
        1 => Some(45.0),
        2..=5 => Some(28.0),
        _ => Some(45.0),
    }
}

#[test]
fn restores_quality_when_the_degraded_interval_finishes() {
    let changes = quality_series();
    let replay = QualityReplay::new(&changes).unwrap();
    for tick in 1..=8 {
        assert_eq!(
            replay.quality_at(clock(tick)),
            expected_quality(tick),
            "tick {tick}"
        );
    }
}

#[test]
fn restores_outage_when_quality_and_outage_finish_together() {
    let source = recording();
    let changes = quality_series();
    let quality = QualityReplay::new(&changes).unwrap();
    let rules = outage_rules();
    let mut navigation = NavigationReplay::new(&rules);
    for tick in 1..=8 {
        let record = &source[(tick - 1) as usize];
        let observed = navigation.observe(clock(tick), Some(record)).unwrap();
        assert_eq!(quality.quality_at(clock(tick)), expected_quality(tick));
        if (3..6).contains(&tick) {
            assert_eq!(observed, ReplayObservation::Unavailable, "tick {tick}");
        } else {
            assert_eq!(observed, ReplayObservation::Fresh(*record), "tick {tick}");
        }
    }
    assert_eq!(quality.quality_at(clock(6)), Some(45.0));
}

#[test]
fn orders_start_overlap_and_shared_end_events() {
    let annotations = markers();
    let mut replay = AnnotationReplay::<16>::new(&annotations);
    for tick in 1..=8 {
        replay.observe(clock(tick), tick).unwrap();
    }
    let records: Vec<_> = replay.records().collect();
    assert_eq!(
        records,
        [
            record(2, 0, AuditKind::Start),
            record(3, 1, AuditKind::Start),
            record(3, 0, AuditKind::Overlap),
            record(3, 1, AuditKind::Overlap),
            record(6, 0, AuditKind::End),
            record(6, 1, AuditKind::End),
        ]
    );
}
