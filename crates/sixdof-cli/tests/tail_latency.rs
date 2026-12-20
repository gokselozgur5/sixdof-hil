#![forbid(unsafe_code)]

use sixdof_dynamics::{MassProperties, RigidBody6Dof, SimClock, SimError, Wrench};
use sixdof_env::{air_density, isa_atmosphere, DrydenGust};
use sixdof_hil_proto::{
    ack::Ack,
    header::{FrameKind, Header},
    lockstep::Lockstep,
    wire::{HilWireFrame, WireError},
};
use sixdof_sensors::{ideal_imu, ideal_pvt, simulated_pressure, IdealImuSample};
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

fn tick(plant: &mut Plant, gust: &mut DrydenGust, link: &mut Lockstep<[u8; 8]>) -> IdealImuSample {
    let clock = plant.clock;
    let altitude_m = -plant.body.pos_ned[2];
    let atmosphere = isa_atmosphere(altitude_m)
        .expect("finite altitude")
        .expect("ISA range");
    black_box(air_density(atmosphere).expect("valid air density"));
    let imu = ideal_imu(&plant.body, GRAVITY_NED, GRAVITY_NED).expect("valid imu");
    if sensor_due(clock.tick, BARO_PERIOD_TICKS) {
        black_box(simulated_pressure(altitude_m).expect("altitude within ISA"));
    }
    if sensor_due(clock.tick, GNSS_PERIOD_TICKS) {
        black_box(ideal_pvt(&plant.body).expect("valid pvt"));
    }
    exchange(link, clock.tick.to_le_bytes(), clock.tick);
    let [north, east, _] = gust.step(clock.dt_ns).expect("fixed gust time step");
    plant.step([north, east, 0.0]).expect("valid plant step");
    assert_eq!(plant.clock.tick, link.tick());
    imu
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

const IMU_PERIOD_TICKS: u64 = 1;
const BARO_PERIOD_TICKS: u64 = 20;
const GNSS_PERIOD_TICKS: u64 = 100;

fn sensor_due(tick: u64, period_ticks: u64) -> bool {
    tick.is_multiple_of(period_ticks)
}

fn due_sensor_count(tick: u64) -> u8 {
    u8::from(sensor_due(tick, IMU_PERIOD_TICKS))
        + u8::from(sensor_due(tick, BARO_PERIOD_TICKS))
        + u8::from(sensor_due(tick, GNSS_PERIOD_TICKS))
}

fn coincident_deadlines(tick: u64) -> bool {
    due_sensor_count(tick) >= 2
}

#[test]
fn integer_deadlines_mark_ordinary_and_coincident_ticks() {
    assert_eq!(due_sensor_count(1), 1);
    assert!(!coincident_deadlines(1));
    assert_eq!(due_sensor_count(20), 2);
    assert!(coincident_deadlines(20));
    assert_eq!(due_sensor_count(100), 3);
    assert!(coincident_deadlines(100));
}

const WARMUP: u64 = 128;
const SAMPLES: u64 = 10_000;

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
        let imu = black_box(tick(&mut plant, &mut gust, &mut link));
        assert!(imu.specific_force_b.into_iter().all(f64::is_finite));
        if sensor_due(index, BARO_PERIOD_TICKS) {
            let pressure = simulated_pressure(-plant.body.pos_ned[2]).expect("ISA");
            assert!(
                pressure.is_finite() && pressure > 0.0,
                "pressure at {index}"
            );
        }
    }
    assert_eq!(plant.clock.tick, WARMUP + SAMPLES);
    assert_eq!(plant.clock.time_ns, (WARMUP + SAMPLES) * DT_NS);
    assert!(plant.body.pos_ned[2] > -1000.0);
    assert_ne!(plant.body.pos_ned[..2], [0.0; 2]);
}

fn partition_sample_ticks() -> (Vec<u64>, Vec<u64>) {
    let mut ordinary = Vec::new();
    let mut coincident = Vec::new();
    for tick in WARMUP..WARMUP + SAMPLES {
        if coincident_deadlines(tick) {
            coincident.push(tick);
        } else {
            ordinary.push(tick);
        }
    }
    (ordinary, coincident)
}

#[test]
fn ordinary_and_coincident_ticks_cover_the_whole_run() {
    let (ordinary, coincident) = partition_sample_ticks();
    assert_eq!(ordinary.len() + coincident.len(), SAMPLES as usize);
    assert_eq!(ordinary.len(), 9_500);
    assert_eq!(coincident.len(), 500);
    assert!(ordinary.iter().all(|&tick| !coincident_deadlines(tick)));
    assert!(coincident.iter().all(|&tick| coincident_deadlines(tick)));
    assert_eq!(ordinary.first().copied(), Some(WARMUP));
    assert_eq!(coincident.first().copied(), Some(140));
    assert_eq!(coincident.last().copied(), Some(10_120));
}

type TimedSample = (u64, u64);
type TimedGroup = Vec<TimedSample>;

fn measure_partitioned() -> (TimedGroup, TimedGroup, u128, u128) {
    let setup_start = Instant::now();
    let (mut plant, mut gust, mut link) = warmed_harness();
    let setup_ns = setup_start.elapsed().as_nanos();
    let mut ordinary = Vec::new();
    let mut coincident = Vec::new();
    let batch_start = Instant::now();
    for tick_index in WARMUP..WARMUP + SAMPLES {
        let start = Instant::now();
        black_box(tick(&mut plant, &mut gust, &mut link));
        let sample = (tick_index, start.elapsed().as_nanos() as u64);
        if coincident_deadlines(tick_index) {
            coincident.push(sample);
        } else {
            ordinary.push(sample);
        }
    }
    (
        ordinary,
        coincident,
        batch_start.elapsed().as_nanos(),
        setup_ns,
    )
}

#[test]
fn timed_partition_keeps_every_sample_in_one_group() {
    let (ordinary, coincident, batch_ns, setup_ns) = measure_partitioned();
    assert_eq!(ordinary.len(), 9_500);
    assert_eq!(coincident.len(), 500);
    assert_eq!(ordinary.len() + coincident.len(), SAMPLES as usize);
    assert!(batch_ns > 0 && setup_ns > 0);
}

fn nearest_rank(sorted: &[u64], percentile: f64) -> u64 {
    let rank = ((percentile / 100.0) * sorted.len() as f64).ceil() as usize;
    sorted[rank.saturating_sub(1).min(sorted.len() - 1)]
}

fn worst_sample(samples: &[TimedSample]) -> TimedSample {
    *samples
        .iter()
        .max_by_key(|sample| sample.1)
        .expect("nonempty group")
}

fn report_group(label: &str, samples: &[TimedSample]) {
    let mut latencies: Vec<u64> = samples.iter().map(|sample| sample.1).collect();
    latencies.sort_unstable();
    let (worst_tick, worst_ns) = worst_sample(samples);
    eprintln!(
        "{label}: count {}; min/p50/p95/p99/max ns: {}/{}/{}/{}/{}; \
         worst tick {worst_tick} at {worst_ns} ns",
        latencies.len(),
        latencies[0],
        nearest_rank(&latencies, 50.0),
        nearest_rank(&latencies, 95.0),
        nearest_rank(&latencies, 99.0),
        latencies[latencies.len() - 1]
    );
}

#[test]
fn each_group_reports_distribution_and_worst_tick() {
    let (ordinary, coincident, _, _) = measure_partitioned();
    report_group("ordinary ticks", &ordinary);
    report_group("coincident ticks", &coincident);
    let (ordinary_tick, _) = worst_sample(&ordinary);
    let (coincident_tick, _) = worst_sample(&coincident);
    assert!(!coincident_deadlines(ordinary_tick));
    assert!(coincident_deadlines(coincident_tick));
    assert_eq!(ordinary.len() + coincident.len(), SAMPLES as usize);
}

#[test]
fn tail_latency_records_setup_apart_from_samples() {
    let (ordinary, coincident, batch_ns, setup_ns) = measure_partitioned();
    let compiler = Command::new(option_env!("RUSTC").unwrap_or("rustc"))
        .arg("--version")
        .output()
        .expect("query rustc version");
    assert!(compiler.status.success(), "rustc --version failed");
    eprintln!(
        "Target: {}-{}; compiler: {}; debug_assertions: {}; \
         workload: synthetic RK4, ISA atmosphere, Dryden gusts (seed 17), \
         1 kHz IMU, 50 Hz barometer, 10 Hz GNSS, COBS/CRC-32C command and acknowledgment; \
         step: {DT_NS} ns; warm-up: {WARMUP} ticks; samples: {SAMPLES} ticks; \
         ordinary: {}; coincident: {}; setup: {setup_ns} ns; batch: {batch_ns} ns",
        consts::ARCH,
        consts::OS,
        String::from_utf8_lossy(&compiler.stdout).trim(),
        cfg!(debug_assertions),
        ordinary.len(),
        coincident.len()
    );
    report_group("ordinary ticks", &ordinary);
    report_group("coincident ticks", &coincident);
    assert_eq!(ordinary.len() + coincident.len(), SAMPLES as usize);
    assert!(batch_ns > 0 && setup_ns > 0);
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
