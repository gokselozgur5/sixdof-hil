use sixdof_env::AppliedLoad;
use std::f64::consts::FRAC_PI_2;

/// Invalid input to a tilting force source.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TiltError {
    NonFiniteInput,
    NegativeThrust,
    AngleOutOfRange,
}

/// Resolves thrust at a fixed body-frame offset in meters.
///
/// The tilt angle in radians runs from upward (zero) to forward (pi/2).
/// Thrust is in newtons. The source produces no intrinsic moment.
///
/// # Errors
/// Rejects nonfinite inputs, negative thrust, and angles outside the tilt range.
pub fn tilted_load(
    offset_b: [f64; 3],
    thrust_n: f64,
    tilt_rad: f64,
) -> Result<AppliedLoad, TiltError> {
    if !offset_b.into_iter().all(f64::is_finite) || !thrust_n.is_finite() || !tilt_rad.is_finite() {
        return Err(TiltError::NonFiniteInput);
    }
    if thrust_n < 0.0 {
        return Err(TiltError::NegativeThrust);
    }
    if !(0.0..=FRAC_PI_2).contains(&tilt_rad) {
        return Err(TiltError::AngleOutOfRange);
    }

    let (forward, upward) = if tilt_rad == FRAC_PI_2 {
        (1.0, 0.0)
    } else {
        tilt_rad.sin_cos()
    };
    Ok(AppliedLoad {
        offset_b,
        force_b: [thrust_n * forward, 0.0, -thrust_n * upward],
        torque_b: [0.0; 3],
    })
}
