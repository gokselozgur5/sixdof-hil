# sixdof-hil

Deterministic 6-DOF rigid-body flight dynamics, Allan-variance IMU/GNSS jamming fault injection, and closed-loop hardware-in-the-loop (HIL) simulation specification in Rust.

## Overview

`sixdof-hil` specifies a reproducible, faster-than-real-time flight physics and adversarial sensor fault testbed for unmanned aerial vehicle (UAV) state estimation and autopilot verification.

This repository currently defines the mathematical specification, crate boundaries, and verification invariants prior to workspace implementation.

The planned architecture separates pure fixed-step rigid-body mechanics from environmental disturbances, stochastic sensor synthesis, scheduled fault injection, and deterministic lockstep HIL framing.

## Planned Workspace Crates

| Planned Crate | Responsibility | Primary Contracts |
| --- | --- | --- |
| `sixdof-dynamics` | Quaternion 6-DOF Newton-Euler dynamics, inertia tensor mechanics, WGS-84/NED frame transforms, and fixed-step RK4 integration | `RigidBodyState`, `InertiaTensor`, `Rk4Integrator` |
| `sixdof-env` | International Standard Atmosphere (ISA), WGS-84 gravity, Dryden continuous gust turbulence, wind shear, and actuator lag models | `AtmosphereModel`, `WindField`, `WrenchAllocator` |
| `sixdof-sensors` | Strapdown IMU (accelerometer and gyroscope), barometer, magnetometer, and multi-rate GNSS measurement synthesis | `ImuModel`, `BaroModel`, `GnssReceiver` |
| `sixdof-faults` | Timeline-driven GNSS outage/jamming, pseudorange/position ramp spoofing, IMU bias/scale faults, and rotor degradation | `FaultSchedule`, `FaultEvent`, `SpoofingProfile` |
| `sixdof-hil-proto` | Zero-allocation COBS framing, CRC-32C integrity verification, and lockstep tick-acknowledge binary packets | `HilFrame`, `SensorPacket`, `ActuatorCommandPacket` |
| `sixdof-cli` | Deterministic scenario runner (`TOML`/`JSON`), batch Monte Carlo fault sweeps, and structured telemetry export | `ScenarioConfig`, `SimulationReport` |
