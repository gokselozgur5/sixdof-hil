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

#[derive(Clone, Copy, Debug, PartialEq)]
struct TraceRecord {
    tick: u64,
    time_ns: u64,
    pos_ned: [f64; 3],
    pressure_pa: f64,
}

struct MemoryTrace<const N: usize> {
    records: [Option<TraceRecord>; N],
    len: usize,
    omitted: u64,
}

impl<const N: usize> MemoryTrace<N> {
    fn new() -> Self {
        Self {
            records: [None; N],
            len: 0,
            omitted: 0,
        }
    }

    fn push(&mut self, record: TraceRecord) {
        if self.len < N {
            self.records[self.len] = Some(record);
            self.len += 1;
        } else {
            self.omitted += 1;
        }
    }
}

#[test]
fn memory_trace_keeps_capacity_and_counts_omitted_records() {
    let mut trace = MemoryTrace::<2>::new();
    let record = TraceRecord {
        tick: 1,
        time_ns: DT_NS,
        pos_ned: [0.0, 0.0, -1000.0],
        pressure_pa: 89_874.0,
    };
    trace.push(record);
    trace.push(record);
    trace.push(record);
    assert_eq!((trace.len, trace.omitted), (2, 1));
    assert_eq!(trace.records[0], Some(record));
}

fn record_tick<const N: usize>(
    plant: &Plant,
    pressure_pa: f64,
    trace: &mut Option<&mut MemoryTrace<N>>,
) {
    if let Some(trace) = trace {
        trace.push(TraceRecord {
            tick: plant.clock.tick,
            time_ns: plant.clock.time_ns,
            pos_ned: plant.body.pos_ned,
            pressure_pa,
        });
    }
}

fn run_samples<const N: usize>(trace: Option<&mut MemoryTrace<N>>) -> (Plant, Lockstep<[u8; 8]>) {
    let (mut plant, mut gust, mut link) = warmed_harness();
    let mut trace = trace;
    for _ in WARMUP..WARMUP + SAMPLES {
        let (pressure, _) = black_box(tick(&mut plant, &mut gust, &mut link));
        record_tick(&plant, pressure, &mut trace);
    }
    (plant, link)
}

#[test]
fn traced_and_untraced_runs_produce_identical_states() {
    let (plain, plain_link) = run_samples::<{ SAMPLES as usize }>(None);
    let mut trace = MemoryTrace::<{ SAMPLES as usize }>::new();
    let (traced, traced_link) = run_samples(Some(&mut trace));
    assert_eq!(plain.clock, traced.clock);
    assert_eq!(plain.body, traced.body);
    assert_eq!(
        (plain_link.tick(), traced_link.tick()),
        (traced.clock.tick, traced.clock.tick)
    );
    assert_eq!((trace.len, trace.omitted), (SAMPLES as usize, 0));
}

const FILL_CAPACITY: usize = 256;

#[test]
fn filled_trace_reports_omitted_records_without_changing_state() {
    let (plain, _) = run_samples::<{ SAMPLES as usize }>(None);
    let mut trace = MemoryTrace::<FILL_CAPACITY>::new();
    let (traced, _) = run_samples(Some(&mut trace));
    let expected_omitted = SAMPLES - FILL_CAPACITY as u64;
    eprintln!(
        "Trace capacity: {FILL_CAPACITY}; stored: {}; omitted: {}",
        trace.len, trace.omitted
    );
    assert_eq!(plain.clock, traced.clock);
    assert_eq!(plain.body, traced.body);
    assert_eq!(trace.len, FILL_CAPACITY);
    assert_eq!(trace.omitted, expected_omitted);
    assert!(trace.omitted > 0);
}

fn nearest_rank(sorted: &[u64], percentile: f64) -> u64 {
    let rank = ((percentile / 100.0) * sorted.len() as f64).ceil() as usize;
    sorted[rank.saturating_sub(1).min(sorted.len() - 1)]
}

fn report_distribution(label: &str, samples_ns: &mut [u64], batch_ns: u128, setup_ns: u128) {
    samples_ns.sort_unstable();
    let mean_ns = batch_ns as f64 / SAMPLES as f64;
    eprintln!(
        "{label}: setup {setup_ns} ns; mean {mean_ns:.1} ns/tick; \
         min/p50/p95/p99/max ns: {}/{}/{}/{}/{}",
        samples_ns[0],
        nearest_rank(samples_ns, 50.0),
        nearest_rank(samples_ns, 95.0),
        nearest_rank(samples_ns, 99.0),
        samples_ns[samples_ns.len() - 1]
    );
}

fn measure_ticks<const N: usize>(
    trace: Option<&mut MemoryTrace<N>>,
) -> (Vec<u64>, u128, std::time::Duration) {
    let setup_start = Instant::now();
    let (mut plant, mut gust, mut link) = warmed_harness();
    let mut samples_ns = vec![0_u64; SAMPLES as usize];
    let mut trace = trace;
    let setup = setup_start.elapsed();
    let batch_start = Instant::now();
    for sample in &mut samples_ns {
        let start = Instant::now();
        let (pressure, _) = black_box(tick(&mut plant, &mut gust, &mut link));
        record_tick(&plant, pressure, &mut trace);
        *sample = start.elapsed().as_nanos() as u64;
    }
    (samples_ns, batch_start.elapsed().as_nanos(), setup)
}

#[test]
fn tracing_overhead_records_setup_apart_from_samples() {
    let (mut plain, plain_ns, plain_setup) = measure_ticks::<{ SAMPLES as usize }>(None);
    let mut trace = MemoryTrace::<FILL_CAPACITY>::new();
    let (mut traced, traced_ns, traced_setup) = measure_ticks(Some(&mut trace));
    let compiler = Command::new(option_env!("RUSTC").unwrap_or("rustc"))
        .arg("--version")
        .output()
        .expect("query rustc version");
    assert!(compiler.status.success(), "rustc --version failed");
    eprintln!(
        "Target: {}-{}; compiler: {}; debug_assertions: {}; \
         workload: synthetic RK4, ISA atmosphere, Dryden gusts (seed 17), \
         barometer, ideal IMU, COBS/CRC-32C command and acknowledgment; \
         step: {DT_NS} ns; warm-up: {WARMUP} ticks; samples: {SAMPLES} ticks; \
         trace capacity: {FILL_CAPACITY}",
        consts::ARCH,
        consts::OS,
        String::from_utf8_lossy(&compiler.stdout).trim(),
        cfg!(debug_assertions)
    );
    report_distribution(
        "tracing disabled",
        &mut plain,
        plain_ns,
        plain_setup.as_nanos(),
    );
    report_distribution(
        "in-memory trace",
        &mut traced,
        traced_ns,
        traced_setup.as_nanos(),
    );
    assert_eq!(
        (plain.len(), traced.len()),
        (SAMPLES as usize, SAMPLES as usize)
    );
    assert!(plain_ns > 0 && traced_ns > 0);
    assert!(plain_setup.as_nanos() > 0 && traced_setup.as_nanos() > 0);
    assert_eq!(
        (trace.len, trace.omitted),
        (FILL_CAPACITY, SAMPLES - FILL_CAPACITY as u64)
    );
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
