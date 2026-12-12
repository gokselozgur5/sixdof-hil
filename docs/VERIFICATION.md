# Verification & Physical Invariant Matrix

Every analytical physics model, stochastic sensor generator, and binary HIL frame parser in `sixdof-hil` is gated by quantitative mathematical invariants before merge.

## Analytical Conservation & Attitude Manifold Gates

Under zero external wrench (`F_b = 0`, `tau_b = 0`) for an asymmetric rigid body (`J_x < J_y < J_z`) integrated at `dt = 1 ms` over `10^6` RK4 steps:

- **Rotational Kinetic Energy Conservation:** `T(t) = 0.5 * omega_b(t)^T J omega_b(t)` must satisfy `abs(T(t) - T(0)) / T(0) < 1e-9`.
- **Inertial Angular Momentum Conservation:** `H_n(t) = R(q(t)) J omega_b(t)` must satisfy `norm(H_n(t) - H_n(0)) / norm(H_n(0)) < 1e-9`.
- **Unit-Quaternion Manifold Integrity:** Post-step attitude quaternion norm must satisfy `abs(norm(q(t)) - 1.0) < 1e-12` across sustained multi-axis rotation without gimbal lock.

## Overlapping Allan-Variance Slope Gates

Static zero-motion strapdown IMU synthesis (`N >= 10^6` samples at `dt = 1 ms`) is verified via overlapping Allan deviation `sigma_y(tau)` across cluster times `tau = m * dt`:

```text
sigma_y_analytic(tau) = sqrt( (sigma_rw^2 / tau) + (sigma_rrw^2 * tau / 3) )
```

| Regime | Cluster Window | Target Log-Log Slope | Parameter Extraction Tolerance |
| --- | --- | --- | --- |
| White Rate / Specific-Force Noise (`ARW` / `VRW`) | Short `tau` (`0.01 s .. 1.0 s`) | `-0.50 +/- 0.025` (`-1/2`) | `sigma_y(1 s)` within `5%` of `sigma_arw` / `sigma_vrw` |
| Bias Random Walk (`RRW` / `BRW`) | Long `tau` (`100 s .. 1000 s`) | `+0.50 +/- 0.025` (`+1/2`) | `sigma_y(3 s)` asymptote within `5%` of `sigma_rrw` / `sigma_brw` |

## COBS & CRC-32C Malformed-Frame Gates

| Fault Vector | Expected Decoder Outcome | State Mutation / Panic Budget |
| --- | --- | --- |
| Single-bit and burst bit flips in payload or CRC trailer | `Err(SimError::Crc32cMismatch)` | `0` state writes, `0` panics |
| Interior `0x00` byte or invalid COBS overhead pointer | `Err(SimError::MalformedCobsFrame)` | `0` state writes, `0` panics |
| Truncated frame shorter than header + `4-byte` CRC-32C | `Err(SimError::BufferTooSmall)` | `0` state writes, `0` panics |
| Duplicate, stale, or skipped lockstep `tick` counter | `Err(SimError::OutOfOrderTick)` | `0` state writes, `0` panics |
