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
