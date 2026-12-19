use sixdof_dynamics::SimClock;
use sixdof_faults::{ObservationRule, SensorFault, SensorReplay, TickInterval, TimedReading};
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
    (1..=15)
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

const DEADLINES: [&[u64]; 2] = [&[2, 4, 6, 8, 10, 12, 14], &[3, 6, 9, 12, 15]];

fn baseline_oracle() -> Vec<Frame> {
    let mut frames = vec![[None; 2]; 15];
    for (channel, deadlines) in DEADLINES.into_iter().enumerate() {
        for &tick in deadlines {
            frames[tick as usize - 1][channel] = Some(TimedReading {
                clock: sample_clock(tick),
                value: value(channel, tick),
            });
        }
    }
    frames
}

fn assert_frames(actual: &[Frame], expected: &[Frame], scenario: &str) {
    assert_eq!(actual.len(), expected.len(), "{scenario}");
    for (index, (actual, expected)) in actual.iter().zip(expected).enumerate() {
        for channel in 0..actual.len() {
            assert_eq!(
                actual[channel],
                expected[channel],
                "{scenario}, tick {}, channel {channel}",
                index + 1
            );
        }
    }
}

fn fault_script(start: u64, deadline: u64) -> [ObservationRule<SensorFault>; 2] {
    [
        ObservationRule {
            interval: TickInterval::new(start, deadline + 2).unwrap(),
            replacement: SensorFault::Freeze,
        },
        ObservationRule {
            interval: TickInterval::new(deadline + 2, deadline + 4).unwrap(),
            replacement: SensorFault::Bias(0.5),
        },
    ]
}

#[test]
fn faults_start_on_the_first_eligible_observation() {
    let baseline = baseline_oracle();
    assert_frames(&replay([&[], &[]]), &baseline, "baseline");
    for (channel, deadlines) in DEADLINES.into_iter().enumerate() {
        // Leave two subsequent deadlines to observe the bias and recovery.
        for (index, window) in deadlines.windows(3).enumerate() {
            let (deadline, next) = (window[0], window[1]);
            for start in deadline - 1..=deadline + 1 {
                let rules = fault_script(start, deadline);
                let mut scripts: [&[ObservationRule<SensorFault>]; 2] = [&[], &[]];
                scripts[channel] = &rules;

                let mut expected = baseline.clone();
                if start <= deadline {
                    expected[deadline as usize - 1][channel] = index
                        .checked_sub(1)
                        .and_then(|prior| baseline[deadlines[prior] as usize - 1][channel]);
                }
                expected[next as usize - 1][channel].as_mut().unwrap().value += 0.5;
                let scenario =
                    format!("channel {channel}, deadline tick {deadline}, onset tick {start}");
                assert_frames(&replay(scripts), &expected, &scenario);
            }
        }
    }
}
