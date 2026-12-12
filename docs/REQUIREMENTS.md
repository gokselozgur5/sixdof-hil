# Requirements Specification

This document defines the functional, determinism, conservation, and execution requirements for `sixdof-hil` across milestones `v0.1.0` through `v1.0.0`.

## Functional Requirements

| ID | Category | Requirement | Target Milestone |
| --- | --- | --- | --- |
| `REQ-001` | Rigid-Body Dynamics | Propagate 6-DOF state `[p_n, v_b, q, omega_b]` via quaternion Newton-Euler equations using fixed-step RK4 integration without gimbal singularities. | `v0.1.0` |
| `REQ-002` | Frame Geodesy | Transform vectors across body FRD, local NED, ECEF, and WGS-84 geodetic coordinates (`lat`, `lon`, `alt`) with Somigliana gravity support. | `v0.1.0` / `v0.6.0` |
| `REQ-003` | Atmosphere & Wind | Compute ISA density, pressure, temperature, speed of sound, wind shear, and seeded Dryden continuous gust turbulence at vehicle position. | `v0.2.0` |
| `REQ-004` | Actuation & Wrench | Model first-order motor/servo lag, rate saturation, and control-effectiveness wrench allocation for multirotor, fixed-wing, and tilt-rotor airframes. | `v0.2.0` / `v0.5.0` |
| `REQ-005` | Flight Regimes & Contact | Support nonlinear aerodynamic stability/control derivatives, post-stall blending, tilt-rotor transition dynamics, and landing-gear spring-damper ground contact. | `v0.5.0` |
| `REQ-006` | Strapdown IMU Synthesis | Synthesize 3-axis specific force and angular rate corrupted by misalignment, scale error, white noise (`ARW`/`VRW`), and random-walk bias (`RRW`/`BRW`). | `v0.3.0` |
| `REQ-007` | Baro & Magnetometer | Synthesize barometric pressure altitude and 3-axis geomagnetic measurements with World Magnetic Model (WMM) declination and hard/soft-iron distortion. | `v0.3.0` / `v0.6.0` |
| `REQ-008` | GNSS & RTK Emulation | Synthesize multi-rate PVT, streaming binary UBX/NMEA GNSS frames, and dual-antenna RTK carrier-phase baseline observables with configurable latency. | `v0.3.0` / `v0.6.0` |
| `REQ-009` | Adversarial Faults | Execute scheduled rotor degradation, IMU bias/freeze faults, GNSS carrier outage, multi-emitter RF jamming `C/N0` loss, and coherent ramp/meaconing spoofing. | `v0.3.0` / `v0.7.0` |
| `REQ-010` | Lockstep HIL Framing | Exchange zero-allocation COBS-framed packets protected by CRC-32C with monotonic tick sequence numbers and lockstep command acknowledgments. | `v0.4.0` |
| `REQ-011` | Scenario & Batch Runner | Load declarative `TOML`/`JSON` flight scenarios, execute faster-than-real-time batch Monte Carlo sweeps, and export structured verification reports. | `v0.4.0` |
| `REQ-012` | Arena & Autopilot Suite | Provide a WASM/WebGPU 3D flight arena viewer and lockstep co-simulation adapters for external embedded autopilot stacks. | `v0.7.0` / `v1.0.0` |

## Explicit Non-Goals

- Computational fluid dynamics (CFD) mesh solving or finite-element structural aeroelasticity inside the closed-loop stepping engine.
- Photorealistic camera rendering or ray-traced optical sensor synthesis for visual SLAM pipelines.
- Wall-clock thread sleeping inside physics, environment, fault, or sensor crates; lockstep time advances strictly by discrete tick indices.
- Unsound memory access (`unsafe`) or per-tick heap allocations along the simulation hot path.

## Determinism, Conservation & Performance Requirements

| ID | Category | Invariant / Budget | Target Bound |
| --- | --- | --- | --- |
| `REQ-013` | Bit-Exact Determinism | Identical scenario config, explicit 64-bit PRNG seed, and actuator input stream yield identical state and wire bytes across runs. | `0` bit divergence |
| `REQ-014` | Kinetic Energy Conservation | Rotational kinetic energy `T = 0.5 * omega^T J omega` under zero external wrench over `10^6` RK4 steps at `dt = 1 ms`. | Relative drift `< 1e-9` |
| `REQ-015` | Momentum Conservation | Inertial angular momentum `H_n = R(q) J omega` Euclidean norm and direction under torque-free tumbling over `10^6` steps. | Relative drift `< 1e-9` |
| `REQ-016` | Attitude Normalization | Unit-quaternion Euclidean norm `norm(q)` across sustained high-rate multi-axis maneuvers. | `abs(norm(q) - 1.0) < 1e-12` |
| `REQ-017` | Allan-Variance Fidelity | Empirical overlapping Allan deviation log-log slopes match analytical `-1/2` (`ARW`/`VRW`) and `+1/2` (`RRW`/`BRW`) asymptotes. | Within `5%` band |
| `REQ-018` | Zero-Alloc Stepping | Per-tick physics integration, turbulence update, fault injection, sensor synthesis, and COBS encoding perform zero heap allocations. | `0` bytes/tick |
| `REQ-019` | Stepping Throughput | Single-core closed-loop `1 kHz` stepping latency (plant + ISA/Dryden + sensors + HIL framing) runs faster than real time. | `< 10 us/tick` (`>= 100x` RT) |
| `REQ-020` | Wire Integrity | Malformed COBS delimiters, truncated payloads, out-of-sequence ticks, and CRC-32C bit flips fail cleanly without state mutation. | `100%` rejection |
| `REQ-021` | Memory & Panic Safety | All workspace library crates enforce `#![forbid(unsafe_code)]` and return typed `SimError` values without panicking on external input. | `0` unsafe blocks |
| `REQ-022` | Monotonic Clock Authority | Simulation time advances via integer nanosecond counters (`u64`) rather than accumulated `f64` additions to eliminate long-run phase drift. | `0 ns` clock drift |
