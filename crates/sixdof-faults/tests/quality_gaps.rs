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

fn observations() -> [[f64; 3]; 6] {
    [
        [0.0, 1.0, -2.0],
        [1.0, 1.0, -2.0],
        [2.0, 1.0, -2.0],
        [3.0, 1.0, -2.0],
        [4.0, 1.0, -2.0],
        [5.0, 1.0, -2.0],
    ]
}

fn observation_bytes(source: &[[f64; 3]]) -> Vec<u8> {
    source
        .iter()
        .flat_map(|position| position.iter().flat_map(|value| value.to_le_bytes()))
        .collect()
}

#[test]
fn keeps_a_gap_unknown_until_the_next_valid_record() {
    let source = observations();
    let before = observation_bytes(&source);
    let annotations = series();
    let replay = QualityGapReplay::new(&annotations).unwrap();
    let expected = [None, Some(45.0), Some(45.0), None, None, Some(0.0)];
    for (index, (observation, quality)) in source.iter().zip(expected).enumerate() {
        let (logged, reported) = replay.annotate(clock(index as u64 + 1), *observation);
        assert_eq!(logged, *observation);
        assert_eq!(reported, quality, "tick {}", index + 1);
    }
    assert_eq!(observation_bytes(&source), before);
}
