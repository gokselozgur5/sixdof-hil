use sixdof_dynamics::SimClock;
use sixdof_faults::{ObservationRule, SensorFault, SensorReplay, TimedReading};
use sixdof_sensors::PeriodicSchedule;
use std::num::NonZeroU64;

const START: SimClock = sample_clock(0);
type Frame = [Option<TimedReading>; 2];

const fn sample_clock(tick: u64) -> SimClock {
    SimClock {
        tick,
        time_ns: 100 + 10 * tick,
        dt_ns: 10,
    }
}

fn value(channel: usize, tick: u64) -> f64 {
    (100 * channel as u64 + tick) as f64
}

fn replay(scripts: [&[ObservationRule<SensorFault>]; 2]) -> Vec<Frame> {
    let mut clock = START;
    let mut schedules = [20, 30].map(|period| {
        PeriodicSchedule::new(
            NonZeroU64::new(period).unwrap(),
            START.time_ns + period,
            START,
        )
    });
    let mut sensors = scripts.map(SensorReplay::new);
    (1..=12)
        .map(|tick| {
            clock.advance().unwrap();
            std::array::from_fn(|channel| {
                let schedule = &mut schedules[channel];
                let due = schedule
                    .poll(clock)
                    .unwrap_or_else(|err| panic!("tick {tick}, channel {channel}: {err}"))?;
                assert_eq!(
                    due,
                    *due.start()..=*due.start(),
                    "tick {tick}, channel {channel}"
                );
                sensors[channel]
                    .observe(clock, value(channel, tick))
                    .unwrap_or_else(|err| panic!("tick {tick}, channel {channel}: {err:?}"))
            })
        })
        .collect()
}
