use sixdof_dynamics::SimClock;
use sixdof_faults::{
    AnnotationReplay, AuditKind, AuditRecord, NavigationReplay, ObservationRule, QualityChange,
    QualityReplay, ReplayAnnotation, ReplayGap, ReplayObservation, TickInterval,
};
use sixdof_sensors::{PeriodicSchedule, PvtObservation, PvtSample};
use std::num::NonZeroU64;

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

#[test]
fn mixed_rate_deadlines_restore_together_at_tick_six() {
    let source = recording();
    let changes = quality_series();
    let quality = QualityReplay::new(&changes).unwrap();
    let rules = outage_rules();
    let mut navigation = NavigationReplay::new(&rules);
    let start = clock(0);
    let mut quality_rate = PeriodicSchedule::new(NonZeroU64::new(20).unwrap(), 20, start);
    let mut gnss_rate = PeriodicSchedule::new(NonZeroU64::new(30).unwrap(), 30, start);
    let mut quality_ticks = Vec::new();
    let mut gnss_ticks = Vec::new();
    for tick in 1..=8 {
        let now = clock(tick);
        let record = &source[(tick - 1) as usize];
        let observed = navigation.observe(now, Some(record)).unwrap();
        if quality_rate.poll(now).unwrap().is_some() {
            quality_ticks.push((tick, quality.quality_at(now)));
        }
        if gnss_rate.poll(now).unwrap().is_some() {
            gnss_ticks.push((tick, observed));
        }
    }
    assert_eq!(
        quality_ticks,
        [
            (2, Some(28.0)),
            (4, Some(28.0)),
            (6, Some(45.0)),
            (8, Some(45.0))
        ]
    );
    assert_eq!(
        gnss_ticks,
        [
            (3, ReplayObservation::Unavailable),
            (6, ReplayObservation::Fresh(source[5])),
        ]
    );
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
fn overlapping_replay_leaves_the_ground_truth_trajectory_unchanged() {
    let source = recording();
    let before = truth_bytes(&source);
    let changes = quality_series();
    let quality = QualityReplay::new(&changes).unwrap();
    let rules = outage_rules();
    let mut navigation = NavigationReplay::new(&rules);
    for tick in 1..=8 {
        let record = source[(tick - 1) as usize];
        let (kept, reported) = quality.annotate(clock(tick), record);
        assert_eq!(kept, record);
        assert_eq!(reported, expected_quality(tick));
        navigation.observe(clock(tick), Some(&record)).unwrap();
    }
    assert_eq!(truth_bytes(&source), before);
}

type Sample = (u64, Option<u64>, u8);
type ReplayLog = (Vec<Sample>, Vec<AuditRecord>);

fn replay_log() -> ReplayLog {
    let source = recording();
    let changes = quality_series();
    let quality = QualityReplay::new(&changes).unwrap();
    let rules = outage_rules();
    let mut navigation = NavigationReplay::new(&rules);
    let annotations = markers();
    let mut events = AnnotationReplay::<16>::new(&annotations);
    let mut samples = Vec::new();
    for tick in 1..=8 {
        let record = source[(tick - 1) as usize];
        events.observe(clock(tick), tick).unwrap();
        let observed = navigation.observe(clock(tick), Some(&record)).unwrap();
        let tag = match observed {
            ReplayObservation::Unavailable => 0,
            ReplayObservation::Stale(_) => 1,
            ReplayObservation::Fresh(_) => 2,
        };
        samples.push((tick, quality.quality_at(clock(tick)).map(f64::to_bits), tag));
    }
    (samples, events.records().collect())
}

#[test]
fn repeated_overlapping_replays_emit_identical_logs() {
    let first = replay_log();
    for run in 2..=3 {
        assert_eq!(replay_log(), first, "run {run}");
    }
}

fn first_mismatch(actual: &[Sample], expected: &[Sample]) -> Option<usize> {
    actual
        .iter()
        .zip(expected)
        .position(|(left, right)| left != right)
}

#[test]
fn overlapping_timeline_keeps_the_smallest_mismatch() {
    let (samples, _) = replay_log();
    let expected: Vec<_> = (1..=8)
        .map(|tick| {
            let tag = if (3..6).contains(&tick) { 0 } else { 2 };
            (tick, expected_quality(tick).map(f64::to_bits), tag)
        })
        .collect();
    assert_eq!(first_mismatch(&samples, &expected), None);

    let mut changed = expected.clone();
    changed[5].2 = 0;
    assert_eq!(first_mismatch(&samples, &changed), Some(5));
    changed[0].1 = Some(0);
    assert_eq!(first_mismatch(&samples, &changed), Some(0));
}
