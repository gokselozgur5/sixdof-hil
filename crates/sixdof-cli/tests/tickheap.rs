#![forbid(unsafe_code)]

use allocation_counter::measure;
use sixdof_dynamics::{MassProperties, RigidBody6Dof, SimClock, SimError, Wrench};
use sixdof_env::DrydenGust;
use sixdof_faults::{ObservationRule, SensorFault, SensorReplay, TickInterval};
use sixdof_hil_proto::{
    ack::Ack,
    header::{FrameKind, Header},
    lockstep::Lockstep,
    wire::{HilWireFrame, WireError},
};
use sixdof_sensors::simulated_pressure;
use std::{env::consts, hint::black_box, process::Command};

#[test]
fn counter_measures_a_transient_heap_allocation() {
    measure(|| {});
    let counts = measure(|| {
        let buffer = Box::new(black_box([0_u8; 64]));
        drop(black_box(buffer));
    });

    eprintln!("Transient allocation control: {counts:?}");
    assert!(counts.count_total > 0, "{counts:?}");
    assert!(counts.bytes_total >= 64, "{counts:?}");
    assert_eq!((counts.count_current, counts.bytes_current), (0, 0));
}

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
fn synthetic_plant_advances_from_its_initial_state() {
    let mut plant = Plant::new();
    plant.step([0.0; 3]).expect("initial plant step");
    assert!(plant.body.pos_ned[2] > -1000.0);
}

fn tick(
    plant: &mut Plant,
    gust: &mut DrydenGust,
    fault: &mut SensorReplay<'_>,
    link: &mut Lockstep<[u8; 8]>,
) -> (f64, f64) {
    let clock = plant.clock;
    let pressure = simulated_pressure(-plant.body.pos_ned[2]).expect("altitude within ISA");
    let reading = fault
        .observe(clock, pressure)
        .expect("valid sensor observation")
        .expect("bias preserves the reading");
    let payload = reading.value.to_le_bytes();
    link.queue(payload).expect("previous command acknowledged");
    let command = round_trip(
        HilWireFrame {
            header: Header {
                kind: FrameKind::Command,
                tick: link.tick(),
            },
            payload: link.pending().expect("queued command"),
        },
        clock.tick,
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

    let [north, east, _] = gust.step(clock.dt_ns).expect("fixed gust time step");
    plant.step([north, east, 0.0]).expect("valid plant step");
    assert_eq!(plant.clock.tick, link.tick());
    (pressure, reading.value)
}

const WARMUP: u64 = 128;
const SAMPLES: u64 = 10_000;

#[test]
fn warmed_local_lockstep_ticks_do_not_allocate() {
    let start = WARMUP + SAMPLES / 4;
    let end = WARMUP + SAMPLES / 2;
    let bias = 125.0;
    let rules = [ObservationRule {
        interval: TickInterval::new(start, end).expect("nonempty fault interval"),
        replacement: SensorFault::Bias(bias),
    }];
    let mut fault = SensorReplay::new(&rules);
    let mut plant = Plant::new();
    let mut gust = DrydenGust::new(DT_NS, 35.0, [100.0, 80.0, 50.0], [1.0, 0.8, 0.5], 17)
        .expect("valid seeded gust model");
    let mut link = Lockstep::new(plant.clock.tick);

    for _ in 0..WARMUP {
        black_box(tick(&mut plant, &mut gust, &mut fault, &mut link));
    }
    measure(|| {});
    let counts = measure(|| {
        for index in WARMUP..WARMUP + SAMPLES {
            let (pressure, reading) = black_box(tick(&mut plant, &mut gust, &mut fault, &mut link));
            let expected = if (start..end).contains(&index) {
                pressure + bias
            } else {
                pressure
            };
            assert_eq!(reading, expected, "pressure at tick {index}");
        }
    });

    let compiler = Command::new(option_env!("RUSTC").unwrap_or("rustc"))
        .arg("--version")
        .output()
        .expect("query rustc version");
    assert!(compiler.status.success(), "rustc --version failed");
    eprintln!(
        "Target: {}-{}; compiler: {}; workload: synthetic RK4, ISA barometer, \
         Dryden gusts (seed 17), pressure bias, COBS/CRC-32C command and acknowledgment; \
         step: {DT_NS} ns; warm-up: {WARMUP} ticks; samples: {SAMPLES} ticks; allocations: {counts:?}",
        consts::ARCH,
        consts::OS,
        String::from_utf8_lossy(&compiler.stdout).trim()
    );

    assert_eq!(plant.clock.tick, WARMUP + SAMPLES);
    assert!(plant.body.pos_ned[2] > -1000.0);
    assert_ne!(plant.body.pos_ned[..2], [0.0; 2]);
    assert_eq!(
        (counts.count_total, counts.bytes_total),
        (0, 0),
        "{counts:?}"
    );
}
