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
