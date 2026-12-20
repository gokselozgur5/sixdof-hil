#![forbid(unsafe_code)]

use sixdof_dynamics::{MassProperties, RigidBody6Dof, SimClock, SimError, Wrench};
use sixdof_env::{air_density, isa_atmosphere, DrydenGust};
use sixdof_hil_proto::{
    ack::Ack,
    header::{FrameKind, Header},
    lockstep::Lockstep,
    wire::{HilWireFrame, WireError},
};
use sixdof_sensors::{ideal_imu, simulated_pressure, IdealImuSample};
use std::{env::consts, hint::black_box, process::Command, time::Instant};

const FRAME_CAPACITY: usize = 32;

fn round_trip(frame: HilWireFrame<'_>, expected_tick: u64) -> Result<Header, WireError> {
    let mut scratch = [0; FRAME_CAPACITY];
    let mut encoded = [0; FRAME_CAPACITY];
    let length = frame
        .encode_cobs_crc32c(&mut scratch, &mut encoded)
        .map_err(WireError::Simulation)?;
    let decoded = HilWireFrame::decode_cobs_crc32c(
        black_box(&encoded[..length]),
        expected_tick,
        &mut scratch,
    )?;
    assert_eq!(decoded, frame);
    Ok(decoded.header)
}

#[test]
fn local_frame_rejects_a_different_tick() {
    let frame = HilWireFrame {
        header: Header {
            kind: FrameKind::Acknowledgment,
            tick: 7,
        },
        payload: &[],
    };

    assert_eq!(round_trip(frame, 7), Ok(frame.header));
    assert_eq!(
        round_trip(frame, 8),
        Err(WireError::Simulation(SimError::OutOfOrderTick))
    );
}

fn exchange(link: &mut Lockstep<[u8; 8]>, payload: [u8; 8], tick: u64) {
    link.queue(payload).expect("previous command acknowledged");
    let command = round_trip(
        HilWireFrame {
            header: Header {
                kind: FrameKind::Command,
                tick: link.tick(),
            },
            payload: link.pending().expect("queued command"),
        },
        tick,
    )
    .expect("valid command frame");
    let ack = round_trip(
        HilWireFrame {
            header: Header {
                kind: FrameKind::Acknowledgment,
                tick: command.tick,
            },
            payload: &[],
        },
        link.tick(),
    )
    .expect("valid acknowledgment frame");
    assert_eq!(link.acknowledge(Ack { tick: ack.tick }), Ok(Some(payload)));
}

#[test]
fn local_exchange_releases_one_command_per_tick() {
    let mut link = Lockstep::new(0);
    exchange(&mut link, 1.0_f64.to_le_bytes(), 0);
    assert_eq!((link.tick(), link.pending()), (1, None));
}

fn tick(
    plant: &mut Plant,
    gust: &mut DrydenGust,
    link: &mut Lockstep<[u8; 8]>,
) -> (f64, IdealImuSample) {
    let clock = plant.clock;
    let altitude_m = -plant.body.pos_ned[2];
    let atmosphere = isa_atmosphere(altitude_m)
        .expect("finite altitude")
        .expect("ISA range");
    black_box(air_density(atmosphere).expect("valid air density"));
    let pressure = simulated_pressure(altitude_m).expect("altitude within ISA");
    let imu = ideal_imu(&plant.body, GRAVITY_NED, GRAVITY_NED).expect("valid imu");
    exchange(link, pressure.to_le_bytes(), clock.tick);
    let [north, east, _] = gust.step(clock.dt_ns).expect("fixed gust time step");
    plant.step([north, east, 0.0]).expect("valid plant step");
    assert_eq!(plant.clock.tick, link.tick());
    (pressure, imu)
}

#[test]
fn complete_tick_advances_plant_and_lockstep_together() {
    let mut plant = Plant::new();
    let mut gust = DrydenGust::new(DT_NS, 35.0, [100.0, 80.0, 50.0], [1.0, 0.8, 0.5], 17)
        .expect("valid seeded gust model");
    let mut link = Lockstep::new(plant.clock.tick);
    tick(&mut plant, &mut gust, &mut link);
    assert_eq!((plant.clock.tick, link.tick()), (1, 1));
}

const WARMUP: u64 = 128;
const SAMPLES: u64 = 10_000;
const BUDGET_NS: f64 = 10_000.0;

fn warmed_harness() -> (Plant, DrydenGust, Lockstep<[u8; 8]>) {
    let mut plant = Plant::new();
    let mut gust = DrydenGust::new(DT_NS, 35.0, [100.0, 80.0, 50.0], [1.0, 0.8, 0.5], 17)
        .expect("valid seeded gust model");
    let mut link = Lockstep::new(plant.clock.tick);
    for _ in 0..WARMUP {
        black_box(tick(&mut plant, &mut gust, &mut link));
    }
    (plant, gust, link)
}

#[test]
fn complete_kilohertz_scenario_runs_plant_atmosphere_sensors_and_framing() {
    let (mut plant, mut gust, mut link) = warmed_harness();
    for index in WARMUP..WARMUP + SAMPLES {
        let (pressure, imu) = black_box(tick(&mut plant, &mut gust, &mut link));
        assert!(
            pressure.is_finite() && pressure > 0.0,
            "pressure at {index}"
        );
        assert!(imu.specific_force_b.into_iter().all(f64::is_finite));
    }
    assert_eq!(plant.clock.tick, WARMUP + SAMPLES);
    assert_eq!(plant.clock.time_ns, (WARMUP + SAMPLES) * DT_NS);
    assert!(plant.body.pos_ned[2] > -1000.0);
    assert_ne!(plant.body.pos_ned[..2], [0.0; 2]);
}

fn nearest_rank(sorted: &[u64], percentile: f64) -> u64 {
    let rank = ((percentile / 100.0) * sorted.len() as f64).ceil() as usize;
    sorted[rank.saturating_sub(1).min(sorted.len() - 1)]
}

#[test]
fn warmed_kilohertz_ticks_stay_under_ten_microseconds() {
    let (mut plant, mut gust, mut link) = warmed_harness();
    let mut samples_ns = vec![0_u64; SAMPLES as usize];
    let batch_start = Instant::now();
    for sample in &mut samples_ns {
        let start = Instant::now();
        black_box(tick(&mut plant, &mut gust, &mut link));
        *sample = start.elapsed().as_nanos() as u64;
    }
    let elapsed = batch_start.elapsed();
    samples_ns.sort_unstable();
    let mean_ns = elapsed.as_nanos() as f64 / SAMPLES as f64;
    let throughput = SAMPLES as f64 / elapsed.as_secs_f64();
    let compiler = Command::new(option_env!("RUSTC").unwrap_or("rustc"))
        .arg("--version")
        .output()
        .expect("query rustc version");
    assert!(compiler.status.success(), "rustc --version failed");
    eprintln!(
        "Target: {}-{}; compiler: {}; workload: synthetic RK4, ISA atmosphere, \
         Dryden gusts (seed 17), barometer, ideal IMU, COBS/CRC-32C command and acknowledgment; \
         step: {DT_NS} ns; warm-up: {WARMUP} ticks; samples: {SAMPLES} ticks; \
         mean: {mean_ns:.1} ns/tick; throughput: {throughput:.0} tick/s; \
         min/p50/p95/p99/max ns: {}/{}/{}/{}/{}",
        consts::ARCH,
        consts::OS,
        String::from_utf8_lossy(&compiler.stdout).trim(),
        samples_ns[0],
        nearest_rank(&samples_ns, 50.0),
        nearest_rank(&samples_ns, 95.0),
        nearest_rank(&samples_ns, 99.0),
        samples_ns[samples_ns.len() - 1]
    );
    assert_eq!(plant.clock.tick, WARMUP + SAMPLES);
    assert!(mean_ns.is_finite() && mean_ns > 0.0);
    if cfg!(debug_assertions) {
        eprintln!("Latency budget applies to optimized builds");
    } else {
        assert!(
            mean_ns < BUDGET_NS,
            "mean {mean_ns:.1} ns/tick exceeds {BUDGET_NS:.0} ns"
        );
    }
}

const DT_NS: u64 = 1_000_000;
const GRAVITY_NED: [f64; 3] = [0.0, 0.0, 9.81];

struct Plant {
    body: RigidBody6Dof,
    clock: SimClock,
    mass: MassProperties,
}

impl Plant {
    fn new() -> Self {
        Self {
            body: RigidBody6Dof {
                pos_ned: [0.0, 0.0, -1000.0],
                vel_b: [0.0; 3],
                quat_nb: [1.0, 0.0, 0.0, 0.0],
                omega_b: [0.0; 3],
            },
            clock: SimClock {
                tick: 0,
                time_ns: 0,
                dt_ns: DT_NS,
            },
            mass: MassProperties::new(1.0, [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
                .expect("valid unit mass and inertia"),
        }
    }

    fn step(&mut self, force_b: [f64; 3]) -> Result<(), SimError> {
        let wrench = Wrench {
            force_b,
            torque_b: [0.0; 3],
        };
        self.body
            .step(&mut self.clock, &self.mass, wrench, GRAVITY_NED)
    }
}

#[test]
fn synthetic_plant_advances_one_kilohertz_step() {
    let mut plant = Plant::new();
    plant.step([0.0; 3]).expect("initial plant step");
    assert_eq!(plant.clock.dt_ns, DT_NS);
    assert_eq!(plant.clock.tick, 1);
    assert!(plant.body.pos_ned[2] > -1000.0);
}
