use sixdof_dynamics::{SimClock, SimError};
use sixdof_faults::{FaultInjector, PositionRamp, TickInterval};
use sixdof_sensors::PvtSample;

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

const SAMPLE: PvtSample = PvtSample {
    position_ned: [10.0, 20.0, 30.0],
    velocity_ned: [1.0, 1.0, 1.0],
};

#[test]
fn applies_offset_to_position_and_rate_to_velocity_only_inside() {
    let mut ramp = ramp([0.0, 2.0, 0.0]);
    for (tick, active) in [(99, false), (150, true), (200, false)] {
        let mut sample = SAMPLE;
        ramp.apply(at(tick), &mut sample).unwrap();
        let mut expected = SAMPLE;
        if active {
            expected.position_ned[1] = 21.0;
            expected.velocity_ned[1] = 3.0;
        }
        assert_eq!(sample, expected, "tick {tick}");
    }
}

#[test]
fn non_finite_rate_or_result_leaves_the_sample_unchanged() {
    for (rate, start) in [(f64::NAN, 1.0), (f64::INFINITY, 1.0), (f64::MAX, f64::MAX)] {
        let mut sample = SAMPLE;
        sample.velocity_ned[1] = start;
        let before = sample;
        let result = ramp([0.0, rate, 0.0]).apply(at(150), &mut sample);
        assert_eq!(result, Err(SimError::NonFiniteState), "rate {rate}");
        assert_eq!(sample, before);
    }
}
