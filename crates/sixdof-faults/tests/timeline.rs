use sixdof_dynamics::SimClock;
use sixdof_faults::{QualityChange, QualityReplay};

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
