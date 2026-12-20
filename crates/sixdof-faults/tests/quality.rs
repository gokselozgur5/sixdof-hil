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
