# Milestone Roadmap (v0.1.0 to v1.0.0)

`sixdof-hil` progresses from a foundational quaternion rigid-body kernel to a full electronic-warfare, multi-vehicle, and autopilot lockstep co-simulation suite across eight sequential milestones.

## Delivery Matrix & Definition of Done

| Milestone | Primary Crates | Deliverable Scope | Definition of Done (DoD) |
| --- | --- | --- | --- |
| `v0.1.0 Rigid-Body 6-DOF & RK4 Kinematics` | `sixdof-dynamics` | Quaternion Newton-Euler equations, inertia tensor math, NED/body transforms, fixed-step RK4 | Torque-free energy and inertial angular momentum drift `< 1e-9` over `10^6` steps; `abs(norm(q) - 1) < 1e-12` |
| `v0.2.0 Propulsion, Aerodynamics & Atmosphere` | `sixdof-env` | ISA atmosphere, uniform gravity, seeded Dryden gust turbulence, wind shear, first-order actuator lag | Analytical ISA altitude profile match; deterministic seeded gust replay; zero-alloc wrench update |
| `v0.3.0 Sensor Suite & Adversarial Fault Injector` | `sixdof-sensors`, `sixdof-faults` | Allan-variance IMU (`ARW`/`RRW`, `VRW`/`BRW`), baro, mag, PVT GNSS, scheduled outage/ramp spoofing | Empirical overlapping Allan slopes within `5%` of `-1/2` and `+1/2`; deterministic fault onset timing |
| `v0.4.0 Closed-Loop Lockstep HIL Harness` | `sixdof-hil-proto`, `sixdof-cli` | Zero-alloc COBS + CRC-32C binary transport, `TOML`/`JSON` scenario runner, Monte Carlo sweep CLI | `100%` malformed/corrupted frame rejection; `0` heap allocations/tick; bit-exact golden replay digest |
| `v0.5.0 Fixed-Wing, Tilt-Rotor VTOL & Ground Contact Mechanics` | `sixdof-vehicles` | Nonlinear aerodynamic stability/control derivatives, stall blending, tilt-rotor transition, gear spring-damper | Trim equilibrium residual `< 1e-6`; continuous force/torque across tilt transition and gear touchdown |
| `v0.6.0 WGS-84/WMM Geodesy, Binary UBX/NMEA & RTK Emulation` | `sixdof-env`, `sixdof-gnss-proto` | Somigliana ellipsoidal gravity, WMM geomagnetic field, streaming UBX/NMEA frames, dual-antenna RTK baseline | Round-trip ECEF/WGS-84 accuracy `< 1e-4 m`; valid UBX/NMEA checksums; carrier-phase RTK baseline verification |
| `v0.7.0 Electronic Warfare Scenarios & WebGPU 3D Flight Arena` | `sixdof-faults`, `sixdof-viz` | Multi-emitter RF jamming `C/N0` degradation, coherent meaconing trajectories, WASM/WebGPU 3D flight viewer | Path-loss `C/N0` attenuation match; read-only 3D arena replay without perturbing deterministic plant state |
| `v1.0.0 Autopilot Co-Simulation Suite, Conservation Proofs & Release` | `sixdof-cli`, workspace | Lockstep adapters for embedded flight stacks, automated conservation/Allan test certificates, `1.0.0` release | Closed-loop autopilot co-simulation passes fault sweeps; `< 10 us/tick` throughput proof; `1.0.0` API seal |

## Milestone Progression Rules

- **Sequential Gate Enforcement:** Each milestone closes only when every Definition of Done analytical test, zero-allocation check, and CI lint gate passes with zero warnings.
- **Backward Invariant Preservation:** Higher-order vehicle, geodesy, and electronic-warfare extensions must preserve `v0.1.0` conservation tolerances and `v0.4.0` zero-allocation hot-path budgets.
- **Specification Synchrony:** Any modification to public trait contracts, binary wire framing, or tolerance bounds must update the corresponding Phase-0 document in the same pull request.
