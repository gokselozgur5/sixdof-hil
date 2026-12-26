use sixdof_dynamics::SimClock;
use sixdof_faults::{AnnotationReplay, AuditKind, AuditRecord, ReplayAnnotation, TickInterval};

const SOURCE: [f64; 9] = [1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 9.0];

fn annotation(channel: usize, start: u64, end: u64) -> ReplayAnnotation {
    let interval = TickInterval::new(start, end).unwrap();
    ReplayAnnotation { channel, interval }
}

/// Observes every tick and checks that each reading comes back bit for bit.
fn replay(annotations: &[ReplayAnnotation]) -> Vec<AuditRecord> {
    let source = SOURCE;
    let mut replay = AnnotationReplay::<16>::new(annotations);
    for (tick, reading) in (0..).zip(&source) {
        let clock = SimClock {
            tick,
            time_ns: tick * 10,
            dt_ns: 10,
        };
        let observed = replay.observe(clock, *reading).unwrap();
        assert_eq!(observed.to_bits(), SOURCE[tick as usize].to_bits());
    }
    assert_eq!(source.map(f64::to_bits), SOURCE.map(f64::to_bits));
    assert_eq!(replay.dropped(), 0);
    replay.records().collect()
}

fn record(tick: u64, channel: usize, kind: AuditKind) -> AuditRecord {
    AuditRecord {
        tick,
        channel,
        kind,
    }
}

#[test]
fn slice_order_does_not_change_the_records() {
    let (first, second) = (annotation(0, 2, 5), annotation(1, 3, 7));
    let expected = [
        record(2, 0, AuditKind::Start),
        record(3, 1, AuditKind::Start),
        record(3, 0, AuditKind::Overlap),
        record(3, 1, AuditKind::Overlap),
        record(5, 0, AuditKind::End),
        record(7, 1, AuditKind::End),
    ];
    assert_eq!(replay(&[first, second]), expected);
    assert_eq!(replay(&[second, first]), expected);
}

fn transitions(records: &[AuditRecord], channel: usize) -> Vec<AuditRecord> {
    records
        .iter()
        .copied()
        .filter(|r| r.channel == channel && r.kind != AuditKind::Overlap)
        .collect()
}

#[test]
fn an_unrelated_channel_does_not_move_start_or_end() {
    let (first, second) = (annotation(0, 2, 5), annotation(1, 3, 7));
    let expected = [record(2, 0, AuditKind::Start), record(5, 0, AuditKind::End)];
    for annotations in [&[first][..], &[first, second], &[second, first]] {
        assert_eq!(transitions(&replay(annotations), 0), expected);
    }
}

#[test]
fn same_tick_records_do_not_follow_slice_order() {
    let [a, b, c] = [
        annotation(0, 2, 5),
        annotation(1, 2, 5),
        annotation(2, 5, 7),
    ];
    let expected = [
        record(2, 0, AuditKind::Start),
        record(2, 1, AuditKind::Start),
        record(2, 0, AuditKind::Overlap),
        record(2, 1, AuditKind::Overlap),
        record(5, 0, AuditKind::End),
        record(5, 1, AuditKind::End),
        record(5, 2, AuditKind::Start),
        record(7, 2, AuditKind::End),
    ];
    for order in [
        [a, b, c],
        [a, c, b],
        [b, a, c],
        [b, c, a],
        [c, a, b],
        [c, b, a],
    ] {
        assert_eq!(replay(&order), expected, "slice order {order:?}");
    }
}
