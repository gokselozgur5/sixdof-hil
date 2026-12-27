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

## Cross-Platform IEEE-754 & Seeded PRNG Determinism Rules

- **Portable PRNG Only:** Stochastic draws in `sixdof-env`, `sixdof-sensors`, and `sixdof-faults` must use an explicit, platform-independent seeded algorithm (such as `ChaCha8Rng` or `Xoshiro256StarStar`) rather than `OsRng` or C `rand()`.
- **Canonical Floating-Point Ordering:** Vector dot products, quaternion multiplications, and RK4 stage accumulations execute in fixed lexical order without non-associative parallel reductions or architecture-dependent FMA auto-contraction.
- **Deterministic Transcendental & Wire Encoding:** Wire packets serialize fields explicitly in little-endian IEEE-754 binary layout, and golden trajectory digests verify reproducible state evolution across `x86_64` and `aarch64` targets.
- **Integer Tick Scheduling:** Multi-rate sensors (`1000 Hz` IMU, `50 Hz` baro, `10 Hz` GNSS) trigger strictly on integer `tick % period_ticks == 0` boundaries derived from `SimClock`.

## Reproduction-First Defect Protocol

1. Every numerical drift, framing edge case, or determinism regression must first be captured as an isolated failing unit or integration test in its own atomic commit.
2. The subsequent fix commit applies the minimal surgical correction required to turn the reproduction test green without relaxing analytical tolerances.

## Continuous Integration Verification Gates

| CI Gate | Command / Check | Pass Criterion |
| --- | --- | --- |
| Formatting & Lint Hygiene | `cargo fmt --all -- --check` and `cargo clippy --workspace --all-targets -- -D warnings` | `0` warnings, `0` unsafe blocks |
| Analytical & Unit Suite | `cargo test --workspace --locked` | `100%` pass on conservation, Allan-slope, and protocol tests |
| Zero-Allocation Hot Path | Custom counting-allocator harness over `10,000` closed-loop HIL ticks | `0` heap allocations after initialization |
| Golden Determinism Replay | SHA-256 digest comparison of two seeded closed-loop fault-injection runs | Bit-exact digest equality |

### Verified Commits

- CI runs for every pull request to `main` and for every push to `main`.
- A pull request run verifies the head of the pull request merged with `main`, not each commit below the head.
- A rebase merge of several commits is one push, and the push run verifies its tip only, so the commits below the tip have no check run on `main`.
- A commit below a tip need not build or pass, because a reproduction commit fails by design until the fix that follows it.
- In a bisection of `main`, pass over a commit that cannot be tested with `git bisect skip`, or with exit code `125` from the script of `git bisect run`.
