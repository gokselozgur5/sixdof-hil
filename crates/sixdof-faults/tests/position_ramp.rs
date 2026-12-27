use sixdof_dynamics::SimClock;
use sixdof_faults::{PositionRamp, TickInterval};

fn ramp(rate_ned_m_s: [f64; 3]) -> PositionRamp {
    PositionRamp {
        interval: TickInterval::new(100, 200).unwrap(),
        rate_ned_m_s,
    }
}

fn at(tick: u64) -> SimClock {
    let dt_ns = 10_000_000;
    SimClock {
        tick,
        time_ns: tick * dt_ns,
        dt_ns,
    }
}

#[test]
fn offset_grows_from_the_start_of_a_half_open_interval() {
    let ramp = ramp([0.0, 2.0, 0.0]);
    for (tick, east) in [(99, 0.0), (100, 0.0), (200, 0.0)] {
        assert_eq!(ramp.offset_ned(at(tick)).unwrap(), [0.0, east, 0.0]);
    }
    for (tick, east) in [(150, 1.0), (199, 1.98)] {
        let [n, e, d] = ramp.offset_ned(at(tick)).unwrap();
        assert_eq!([n, d], [0.0, 0.0]);
        assert!((e - east).abs() < 1e-12, "tick {tick}: {e}");
    }
}
