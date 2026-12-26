use sixdof_dynamics::{RigidBody6Dof, SimClock, SimError};
use sixdof_sensors::{simulated_pressure, BaroSensor, SensorModel};
use std::num::NonZeroU64;

const DT_NS: u64 = 125_000_000;
const INITIAL_PA: f64 = 101_325.0;

fn clock(tick: u64) -> SimClock {
    SimClock {
        tick,
        time_ns: tick * DT_NS,
        dt_ns: DT_NS,
    }
}

fn sensor() -> BaroSensor {
    BaroSensor::new(NonZeroU64::new(2 * DT_NS).unwrap(), 2 * DT_NS, clock(0))
}

const STEP: RigidBody6Dof = RigidBody6Dof {
    pos_ned: [0.0, 0.0, -1000.0],
    vel_b: [0.0; 3],
    quat_nb: [1.0, 0.0, 0.0, 0.0],
    omega_b: [0.0; 3],
};

#[test]
fn pressure_step_matches_exponential_at_scheduled_readings() {
    let mut baro = sensor();
    baro.reset_pressure_lag(INITIAL_PA, 0.5).unwrap();
    let target = simulated_pressure(1000.0).unwrap();
    let mut previous = INITIAL_PA;
    for tick in 1..=16 {
        let reading = baro.sample(clock(tick), &STEP, &mut ()).unwrap();
        if tick % 2 == 1 {
            assert_eq!(reading, None);
        } else {
            let reading = reading.unwrap();
            let elapsed_s = tick as f64 / 8.0;
            let expected = target + (INITIAL_PA - target) * (-elapsed_s / 0.5).exp();
            assert!(
                (reading - expected).abs() < 1e-8,
                "tick {tick}: {reading} vs {expected}"
            );
            assert!((target..=previous).contains(&reading));
            previous = reading;
        }
    }
}

#[test]
fn invalid_resets_preserve_state_and_reset_restarts_the_response() {
    let mut baro = sensor();
    let mut control = sensor();
    for sensor in [&mut baro, &mut control] {
        sensor.reset_pressure_lag(INITIAL_PA, 0.5).unwrap();
        for tick in 1..=2 {
            let _ = sensor.sample(clock(tick), &STEP, &mut ()).unwrap();
        }
    }
    for invalid in [0.0, -0.5, f64::NAN, f64::INFINITY] {
        assert_eq!(
            baro.reset_pressure_lag(95_000.0, invalid),
            Err(SimError::InvalidStepSize)
        );
    }
    for invalid in [0.0, -1.0, f64::NAN, f64::INFINITY] {
        assert_eq!(
            baro.reset_pressure_lag(invalid, 0.5),
            Err(SimError::NonFiniteState)
        );
    }
    for tick in 3..=4 {
        assert_eq!(
            baro.sample(clock(tick), &STEP, &mut ()).unwrap(),
            control.sample(clock(tick), &STEP, &mut ()).unwrap()
        );
    }

    let reset_pa = 95_000.0;
    baro.reset_pressure_lag(reset_pa, 1.0).unwrap();
    assert_eq!(baro.sample(clock(5), &STEP, &mut ()).unwrap(), None);
    let actual = baro.sample(clock(6), &STEP, &mut ()).unwrap().unwrap();
    let target = simulated_pressure(1000.0).unwrap();
    let expected = target + (reset_pa - target) * (-0.25_f64).exp();
    assert!((actual - expected).abs() < 1e-8);
}

#[test]
fn pressure_pulse_between_readings_affects_the_next_sample() {
    let mut baro = sensor();
    baro.reset_pressure_lag(INITIAL_PA, 0.5).unwrap();
    assert_eq!(baro.sample(clock(1), &STEP, &mut ()).unwrap(), None);

    let mut sea_level = STEP;
    sea_level.pos_ned[2] = 0.0;
    let actual = baro.sample(clock(2), &sea_level, &mut ()).unwrap().unwrap();
    let pulse_pa = simulated_pressure(1000.0).unwrap();
    let decay = (-0.25_f64).exp();
    let expected = INITIAL_PA + (pulse_pa - INITIAL_PA) * (1.0 - decay) * decay;
    assert!((actual - expected).abs() < 1e-8);
}
