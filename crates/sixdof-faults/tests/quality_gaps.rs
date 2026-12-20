use sixdof_dynamics::SimClock;
use sixdof_faults::{QualityAnnotation, QualityGapReplay};

fn clock(tick: u64) -> SimClock {
    SimClock {
        tick,
        time_ns: tick.saturating_mul(10),
        dt_ns: 10,
    }
}

fn series() -> [QualityAnnotation; 4] {
    [
        QualityAnnotation {
            tick: 2,
            quality: Some(45.0),
        },
        QualityAnnotation {
            tick: 4,
            quality: None,
        },
        QualityAnnotation {
            tick: 6,
            quality: Some(0.0),
        },
        QualityAnnotation {
            tick: 8,
            quality: Some(45.0),
        },
    ]
}

#[test]
fn replays_a_gap_distinct_from_explicit_zero() {
    let annotations = series();
    let replay = QualityGapReplay::new(&annotations).unwrap();
    let expected = [
        (1, None),
        (2, Some(45.0)),
        (4, None),
        (6, Some(0.0)),
        (8, Some(45.0)),
    ];
    for (tick, quality) in expected {
        assert_eq!(replay.quality_at(clock(tick)), quality, "tick {tick}");
    }
    assert_ne!(replay.quality_at(clock(4)), replay.quality_at(clock(6)));
}
