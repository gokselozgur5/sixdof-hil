# sixdof-hil

Deterministic 6-DOF rigid-body flight dynamics, Allan-variance IMU/GNSS jamming fault injection, and closed-loop hardware-in-the-loop (HIL) simulation specification in Rust.

## Overview

`sixdof-hil` specifies a reproducible, faster-than-real-time flight physics and adversarial sensor fault testbed for unmanned aerial vehicle (UAV) state estimation and autopilot verification.

The crates in the workspace manifest are implemented; items called planned, such as `sixdof-viz`, are not.

The planned architecture separates pure fixed-step rigid-body mechanics from environmental disturbances, stochastic sensor synthesis, scheduled fault injection, and deterministic lockstep HIL framing.

## Demo

```
cargo run --release -p sixdof-demo -- scenarios/crosswind_gnss_denied.toml && open target/demo/crosswind-gnss-denied.html
```

It writes three files under `target/demo`: `crosswind-gnss-denied.html` (self-contained viewer), `crosswind-gnss-denied.json` (the complete recording) and `crosswind-gnss-denied.gnss.csv` (one line per GNSS epoch).

The page replays a body released at 800 m that drifts in a crosswind, with the true path, the reported GNSS positions, the scripted fault intervals and notes on what the recording models.

| Simulated | Not simulated |
| --- | --- |
| Unpowered, uncontrolled rigid body with drag only, no torque | Lift, thrust, controller, autopilot, estimator |
| Horizontal wind interpolated between height layers, ISA air density | Gusts and turbulence |
| GNSS as the true position at a fixed rate | Noise, latency, satellites, signals, receiver |
| Jamming as a scripted outage (no fix, or the last fix repeated) | Signal power |
| Spoofing as a scripted linear position offset, removed at its end | Pseudoranges, receiver tracking |

Nothing consumes the GNSS output, so the faults do not change the flight path.

## Specification Documents

| Document | Scope |
| --- | --- |
| [`docs/REQUIREMENTS.md`](docs/REQUIREMENTS.md) | Functional requirements (`REQ-001`..`REQ-012`), non-goals, and determinism/conservation bounds (`REQ-013`..`REQ-022`) |
| [`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md) | 9-crate dependency DAG, module isolation rules, and zero-allocation Rust trait/state contracts |
| [`docs/VERIFICATION.md`](docs/VERIFICATION.md) | Analytical conservation tolerances, Allan-variance slope gates, COBS/CRC-32C checks, and CI gates |
| [`docs/ROADMAP.md`](docs/ROADMAP.md) | Sequential eight-milestone delivery scope (`v0.1.0`..`v1.0.0`) and Definition of Done criteria |

## Planned Workspace Crates

| Planned Crate | Responsibility | Primary Contracts |
| --- | --- | --- |
| `sixdof-dynamics` | Quaternion 6-DOF Newton-Euler dynamics, inertia tensor mechanics, WGS-84/NED frame transforms, and fixed-step RK4 integration | `RigidBodyState`, `InertiaTensor`, `Rk4Integrator` |
| `sixdof-env` | International Standard Atmosphere (ISA), WGS-84 gravity, Dryden continuous gust turbulence, wind shear, and actuator lag models | `AtmosphereModel`, `WindField`, `WrenchAllocator` |
| `sixdof-sensors` | Strapdown IMU (accelerometer and gyroscope), barometer, magnetometer, and multi-rate GNSS measurement synthesis | `ImuModel`, `BaroModel`, `GnssReceiver` |
| `sixdof-faults` | Timeline-driven GNSS outage/jamming, pseudorange/position ramp spoofing, IMU bias/scale faults, and rotor degradation | `FaultSchedule`, `FaultEvent`, `SpoofingProfile` |
| `sixdof-hil-proto` | Zero-allocation COBS framing, CRC-32C integrity verification, and lockstep tick-acknowledge binary packets | `HilFrame`, `SensorPacket`, `ActuatorCommandPacket` |
| `sixdof-cli` | Deterministic scenario runner (`TOML`/`JSON`), batch Monte Carlo fault sweeps, and structured telemetry export | `ScenarioConfig`, `SimulationReport` |
| `sixdof-vehicles` | Nonlinear fixed-wing derivatives, stall blending, tilt-rotor VTOL transition, and landing-gear contact | `VehicleAirframe`, `FixedWingModel`, `LandingGearContact` |
| `sixdof-gnss-proto` | Streaming binary UBX frames, NMEA-0183 sentences, and dual-antenna RTK carrier-phase baseline framing | `UbxNavPvt`, `NmeaEncoder`, `RtkBaselineFrame` |
| `sixdof-viz` | Read-only WASM/WebGPU 3D real-time HIL flight trajectory, attitude triad, and RF jamming arena viewer | `ArenaTelemetryStream`, `FlightSceneState` |

## Closed-Loop HIL Architecture

Each lockstep simulation tick exchanges deterministic sensor frames and actuator commands without wall-clock jitter.

```mermaid
flowchart LR
    AUTOPILOT["Autopilot Under Test (EKF & Controller)"] --> RX["HIL Decoder (COBS + CRC-32C)"]
    RX --> ENV["Actuator Lag, ISA Atmosphere & Dryden Wind"]
    ENV --> PLANT["6-DOF Rigid-Body RK4 Integrator"]
    PLANT --> SENS["Strapdown IMU, Baro, Mag & GNSS"]
    FAULTS["Scheduled Fault Injector (Jamming & Ramp Spoofing)"] --> SENS
    SENS --> TX["Lockstep Sensor Frame Encoder"]
    TX --> AUTOPILOT
```

## Mathematical Formulation

Let `p_n` denote NED position, `v_b` body-frame linear velocity, `q` the unit body-to-NED attitude quaternion, `omega_b` body-frame angular rate, `m` rigid-body mass, `J` body-frame inertia tensor, and `R(q)` the body-to-NED rotation matrix.

```text
p_dot_n = R(q) v_b
m (v_dot + omega x v) = F_aero + F_thrust + R^T (m g)
J omega_dot + omega x (J omega) = tau
q_dot = 1/2 q (*) [0, omega]
```

Here `(*)` denotes the Hamilton quaternion product, and fixed-step fourth-order Runge-Kutta (RK4) advances `[p_n, v_b, q, omega_b]` at step `dt` with post-step unit-quaternion renormalization.

Discrete-time strapdown gyroscope synthesis parameterizes angle random walk (`sigma_arw`, `rad / sqrt(s)`) and rate random walk (`sigma_rrw`, `rad / s^(3/2)`) driven by independent seeded standard normal draws `z_1, z_2 ~ N(0, I_3)`:

```text
omega_tilde_k = omega_k + b_k + (sigma_arw / sqrt(dt)) * z_1
b_{k+1} = b_k + (sigma_rrw * sqrt(dt)) * z_2
```

Accelerometer synthesis follows the analogous velocity random walk (`sigma_vrw`) and bias random walk (`sigma_brw`) recursion on specific force `f_b = R^T (a_n - g_n)`, while GNSS spoofing applies scheduled position/velocity ramp offsets `p_tilde_n(t) = p_n(t) + r_spoof * max(0, t - t_onset)` or complete carrier outage masks.

## Determinism & Physical Invariants

| Invariant | Verification Requirement | Target Bound |
| --- | --- | --- |
| Seeded Reproducibility | Identical scenario config, PRNG seed, and actuator input stream produce identical state and sensor byte streams across runs | Bit-exact match |
| Torque-Free Conservation | Rotational kinetic energy `1/2 omega^T J omega` and inertial angular momentum `R(q) J omega` under zero external wrench | Relative drift `< 1e-9` |
| Attitude Manifold Integrity | Unit-quaternion Euclidean norm `norm(q)` across high-rate multi-axis maneuvers without gimbal singularity | `abs(norm(q) - 1) < 1e-12` |
| Allan-Variance Fidelity | Empirical overlapping Allan deviation matches analytical `-1/2` (ARW/VRW) and `+1/2` (RRW/BRW) slopes | Within `5%` statistical band |
| Memory & Transport Safety | Workspace-wide `#![forbid(unsafe_code)]`, zero heap allocation per simulation tick, and CRC-32C packet rejection on bit flips | `100%` malformed-frame rejection |

## Milestone Roadmap

| Milestone | Deliverable Scope |
| --- | --- |
| `v0.1.0 Rigid-Body 6-DOF & RK4 Kinematics` | Quaternion Newton-Euler dynamics, inertia tensor mechanics, WGS-84/NED frames, and fixed-step RK4 |
| `v0.2.0 Propulsion, Aerodynamics & Atmosphere` | ISA atmosphere, Dryden wind turbulence and shear, motor/servo lag dynamics, and wrench allocation |
| `v0.3.0 Sensor Suite & Adversarial Fault Injector` | Seeded Allan-variance IMU noise, baro/mag models, GNSS outage/spoofing ramps, and rotor failure modes |
| `v0.4.0 Closed-Loop Lockstep HIL Harness` | Deterministic COBS/CRC binary HIL transport, scenario TOML/JSON runner, and autopilot verification suite |
| `v0.5.0 Fixed-Wing, Tilt-Rotor VTOL & Ground Contact Mechanics` | Nonlinear aerodynamic stability/control derivatives, stall blending, tilt-rotor transition dynamics, and landing-gear spring-damper contact |
| `v0.6.0 WGS-84/WMM Geodesy, Binary UBX/NMEA & RTK Emulation` | Somigliana gravity, World Magnetic Model declination, streaming binary UBX/NMEA GNSS frames, and dual-antenna RTK carrier-phase baseline |
| `v0.7.0 Electronic Warfare Scenarios & WebGPU 3D Flight Arena` | Multi-emitter RF jamming C/N0 degradation, coherent meaconing/spoofing trajectories, and WASM/WebGPU 3D real-time HIL flight viewer |
| `v1.0.0 Autopilot Co-Simulation Suite, Conservation Proofs & Release` | Lockstep integration adapters for embedded flight stacks, analytical conservation/Allan-slope test certificates, and 1.0 release |

## License

Licensed under the MIT License; see [`LICENSE`](LICENSE) for full terms.
