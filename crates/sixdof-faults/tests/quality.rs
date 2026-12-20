use sixdof_dynamics::SimClock;
use sixdof_faults::{QualityChange, QualityReplay};

fn clock(tick: u64) -> SimClock {
    SimClock {
        tick,
        time_ns: tick.saturating_mul(10),
        dt_ns: 10,
    }
}

fn series() -> [QualityChange; 3] {
    [
        QualityChange {
            tick: 2,
            quality: 45.0,
        },
        QualityChange {
            tick: 4,
            quality: 28.0,
        },
        QualityChange {
            tick: 6,
            quality: 45.0,
        },
    ]
}

#[test]
fn reports_recorded_quality_at_exact_boundaries() {
    let changes = series();
    let replay = QualityReplay::new(&changes).unwrap();
    let expected = [
        (1, None),
        (2, Some(45.0)),
        (4, Some(28.0)),
        (6, Some(45.0)),
    ];
    for (tick, quality) in expected {
        assert_eq!(replay.quality_at(clock(tick)), quality, "tick {tick}");
    }
}

fn trajectory() -> [[f64; 3]; 4] {
    [
        [0.0, 1.0, -2.0],
        [1.0, 1.0, -2.0],
        [2.0, 1.0, -2.0],
        [3.0, 1.0, -2.0],
    ]
}

fn trajectory_bytes(source: &[[f64; 3]]) -> Vec<u8> {
    source
        .iter()
        .flat_map(|position| position.iter().flat_map(|value| value.to_le_bytes()))
        .collect()
}

#[test]
fn keeps_quality_changes_off_the_source_trajectory() {
    let source = trajectory();
    let before = trajectory_bytes(&source);
    let changes = series();
    let replay = QualityReplay::new(&changes).unwrap();
    let expected = [None, Some(45.0), Some(45.0), Some(28.0)];
    for (index, (position, quality)) in source.iter().zip(expected).enumerate() {
        let (observed, reported) = replay.annotate(clock(index as u64 + 1), *position);
        assert_eq!(observed, *position);
        assert_eq!(reported, quality);
    }
    assert_eq!(trajectory_bytes(&source), before);
}
