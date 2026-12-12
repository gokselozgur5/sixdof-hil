# System Architecture

`sixdof-hil` enforces a strict directed acyclic dependency graph (DAG) across nine planned workspace crates so rigid-body kinematics, airframe aerodynamics, stochastic sensors, adversarial faults, wire protocols, and visualization remain decoupled.

## Workspace Crate Dependency DAG

```mermaid
flowchart TD
    CLI["sixdof-cli (Scenario Runner & Batch Sweeps)"] --> VEH["sixdof-vehicles (Multirotor, Fixed-Wing & VTOL)"]
    CLI --> FAULT["sixdof-faults (Jamming, Spoofing & Actuator Faults)"]
    CLI --> HIL["sixdof-hil-proto (Lockstep COBS + CRC-32C)"]
    CLI --> GNSS["sixdof-gnss-proto (Binary UBX, NMEA & RTK)"]
    VIZ["sixdof-viz (WASM/WebGPU 3D Flight Arena)"] --> HIL
    VEH --> ENV["sixdof-env (ISA, WGS-84/WMM, Dryden Wind)"]
    VEH --> DYN["sixdof-dynamics (6-DOF Newton-Euler & RK4)"]
    FAULT --> SENS["sixdof-sensors (IMU, Baro, Mag & GNSS)"]
    FAULT --> VEH
    GNSS --> SENS
    HIL --> SENS
    SENS --> ENV
    SENS --> DYN
    ENV --> DYN
```

## Conflict-Free Module Ownership Rules

| Planned Crate | Milestone | Owned Responsibility | Prohibited Reverse Dependencies |
| --- | --- | --- | --- |
| `sixdof-dynamics` | `v0.1.0` | Quaternion 6-DOF state, inertia tensor math, frame rotations, fixed-step RK4 | Zero dependencies on atmosphere, sensors, faults, I/O, or clocks |
| `sixdof-env` | `v0.2.0` / `v0.6.0` | ISA atmosphere, Somigliana WGS-84 gravity, WMM geomagnetic field, Dryden wind | Must not depend on sensor noise, fault timelines, or wire framing |
| `sixdof-sensors` | `v0.3.0` | Seeded Allan-variance IMU, barometer, magnetometer, and delayed GNSS observables | Must not parse `TOML`/`JSON`, frame wire packets, or mutate plant state |
| `sixdof-faults` | `v0.3.0` / `v0.7.0` | Deterministic fault schedules, RF jamming `C/N0` loss, ramp/meaconing spoofing | Must inject via typed traits without mutating `sixdof-dynamics` internals |
| `sixdof-hil-proto` | `v0.4.0` | Fixed-capacity COBS encoding, CRC-32C validation, lockstep tick-acknowledge packets | Zero heap allocation; no filesystem or scenario runner coupling |
| `sixdof-cli` | `v0.4.0` / `v1.0.0` | Scenario configuration loader, lockstep co-simulation harness, Monte Carlo reporting | Binary entrypoint only; library crates never import `sixdof-cli` |
| `sixdof-vehicles` | `v0.5.0` | Multirotor wrench allocation, fixed-wing derivatives, VTOL tilt, landing-gear contact | Consumes `sixdof-dynamics` and `sixdof-env`; isolated from sensor/wire layers |
| `sixdof-gnss-proto` | `v0.6.0` | Streaming binary UBX, NMEA-0183 sentences, dual-antenna RTK carrier-phase framing | Pure encoder/decoder over `sixdof-sensors` observables; no physics state ownership |
| `sixdof-viz` | `v0.7.0` | Real-time WASM/WebGPU 3D trajectory, attitude triad, and jamming cone viewer | Read-only telemetry consumer; never steps or perturbs the simulation loop |

### Isolation Invariants

- Each crate owns an exclusive module hierarchy; cross-crate data flow occurs strictly through value types and explicit trait contracts.
- Randomness enters exclusively via caller-supplied seeded PRNG instances in `sixdof-env`, `sixdof-sensors`, and `sixdof-faults`; thread-local RNG state is forbidden.
- No library crate performs wall-clock queries (`std::time::Instant`), filesystem I/O, or socket operations.
