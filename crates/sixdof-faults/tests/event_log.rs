use sixdof_dynamics::SimClock;
use sixdof_faults::{AnnotationReplay, AuditKind, AuditRecord, ReplayAnnotation, TickInterval};

fn clock(tick: u64) -> SimClock {
    SimClock {
        tick,
        time_ns: tick.saturating_mul(10),
        dt_ns: 10,
    }
}

fn annotation(channel: usize, start: u64, end: u64) -> ReplayAnnotation {
    ReplayAnnotation {
        channel,
        interval: TickInterval::new(start, end).unwrap(),
    }
}

fn record(tick: u64, channel: usize, kind: AuditKind) -> AuditRecord {
    AuditRecord {
        tick,
        channel,
        kind,
    }
}

#[test]
fn reports_start_end_and_overlap_once_per_interval() {
    let annotations = [annotation(0, 2, 6), annotation(1, 4, 8)];
    let mut replay = AnnotationReplay::<16>::new(&annotations);
    let readings = [1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 9.0];
    for (tick, reading) in readings.into_iter().enumerate() {
        assert_eq!(replay.observe(clock(tick as u64), reading), Ok(reading));
    }
    let records: Vec<_> = replay.records().collect();
    assert_eq!(
        records,
        [
            record(2, 0, AuditKind::Start),
            record(4, 1, AuditKind::Start),
            record(4, 0, AuditKind::Overlap),
            record(4, 1, AuditKind::Overlap),
            record(6, 0, AuditKind::End),
            record(8, 1, AuditKind::End),
        ]
    );
    assert_eq!(replay.dropped(), 0);
}

fn reading_bytes(source: &[f64]) -> Vec<u8> {
    source
        .iter()
        .flat_map(|value| value.to_le_bytes())
        .collect()
}

#[test]
fn counts_dropped_records_without_changing_readings() {
    let source = [1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 9.0];
    let before = reading_bytes(&source);
    let annotations = [annotation(0, 2, 6), annotation(1, 4, 8)];
    let mut replay = AnnotationReplay::<2>::new(&annotations);
    let mut observed = Vec::new();
    for (tick, reading) in source.into_iter().enumerate() {
        observed.push(replay.observe(clock(tick as u64), reading).unwrap());
    }
    assert_eq!(replay.records().count(), 2);
    assert_eq!(replay.dropped(), 4);
    assert_eq!(observed, source);
    assert_eq!(reading_bytes(&source), before);
}
