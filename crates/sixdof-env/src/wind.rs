use std::fmt;

use sixdof_dynamics::{ned_to_body, SimError};

/// Returns vehicle velocity relative to air in body forward/right/down axes.
///
/// Both velocities are in meters per second. Wind is the air velocity in
/// local north/east/down axes. The Hamilton quaternion `quat_nb` maps body
/// axes to NED and is normalized by the frame transform.
///
/// # Errors
/// Returns [SimError::QuaternionDegenerate] for a zero quaternion and
/// [SimError::NonFiniteState] for non-finite inputs or arithmetic overflow.
pub fn relative_air_velocity(
    vel_b: [f64; 3],
    wind_ned: [f64; 3],
    quat_nb: [f64; 4],
) -> Result<[f64; 3], SimError> {
    let wind_b = ned_to_body(quat_nb, wind_ned)?;
    let [u, v, w] = vel_b;
    let relative_b = [u - wind_b[0], v - wind_b[1], w - wind_b[2]];
    if relative_b.into_iter().all(f64::is_finite) {
        Ok(relative_b)
    } else {
        Err(SimError::NonFiniteState)
    }
}

/// Errors from configuring or sampling a wind shear profile.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum WindShearError {
    /// A wind component or height is NaN or infinite.
    NonFiniteInput,
    /// The floor and ceiling do not satisfy `0 < floor < ceiling`.
    InvalidHeightBounds,
}

impl fmt::Display for WindShearError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::NonFiniteInput => "wind shear heights and wind components must be finite",
            Self::InvalidHeightBounds => "wind shear bounds must satisfy 0 < floor < ceiling",
        })
    }
}

impl std::error::Error for WindShearError {}

/// Evaluate linear wind shear in NED meters per second.
///
/// Heights are in meters above ground. The ceiling wind is scaled by the
/// height clamped to the floor and ceiling, divided by the ceiling height.
/// Below the floor (including below ground), wind stays at the floor value.
///
/// # Errors
/// Rejects non-finite inputs and bounds that fail `0 < floor < ceiling`.
pub fn wind_shear_ned(
    height_agl_m: f64,
    floor_m: f64,
    ceiling_m: f64,
    wind_at_ceiling_ned: [f64; 3],
) -> Result<[f64; 3], WindShearError> {
    if ![height_agl_m, floor_m, ceiling_m]
        .into_iter()
        .chain(wind_at_ceiling_ned)
        .all(f64::is_finite)
    {
        return Err(WindShearError::NonFiniteInput);
    }
    if floor_m <= 0.0 || floor_m >= ceiling_m {
        return Err(WindShearError::InvalidHeightBounds);
    }
    let fraction = height_agl_m.clamp(floor_m, ceiling_m) / ceiling_m;
    Ok(wind_at_ceiling_ned.map(|component| component * fraction))
}

/// Horizontal wind, in meters per second, at one height above ground.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WindLayer {
    pub height_agl_m: f64,
    pub north_m_s: f64,
    pub east_m_s: f64,
}

/// Errors from building or sampling a tabulated wind profile.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum WindProfileError {
    /// A height, wind component or layer spacing is NaN or infinite.
    NonFiniteInput,
    /// The table has no layers.
    EmptyTable,
    /// Layer heights are not strictly increasing.
    NonIncreasingHeights,
}

impl fmt::Display for WindProfileError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::NonFiniteInput => "wind profile heights, winds and spacing must be finite",
            Self::EmptyTable => "wind profile table must have at least one layer",
            Self::NonIncreasingHeights => "wind profile heights must be strictly increasing",
        })
    }
}

impl std::error::Error for WindProfileError {}

/// A validated table of wind layers ordered by strictly increasing height.
#[derive(Clone, Copy, Debug)]
pub struct WindProfile<'a> {
    layers: &'a [WindLayer],
}

impl<'a> WindProfile<'a> {
    /// Validate a table without copying it.
    ///
    /// # Errors
    /// Rejects an empty table, non-finite values or spacing, and heights
    /// that repeat or decrease.
    pub fn new(layers: &'a [WindLayer]) -> Result<Self, WindProfileError> {
        if layers.is_empty() {
            return Err(WindProfileError::EmptyTable);
        }
        let finite = |l: &WindLayer| {
            [l.height_agl_m, l.north_m_s, l.east_m_s]
                .into_iter()
                .all(f64::is_finite)
        };
        if !layers.iter().all(finite) {
            return Err(WindProfileError::NonFiniteInput);
        }
        for pair in layers.windows(2) {
            let spacing_m = pair[1].height_agl_m - pair[0].height_agl_m;
            if spacing_m <= 0.0 {
                return Err(WindProfileError::NonIncreasingHeights);
            }
            if !spacing_m.is_finite() {
                return Err(WindProfileError::NonFiniteInput);
            }
        }
        Ok(Self { layers })
    }

    /// The validated layers, lowest first.
    pub fn layers(&self) -> &'a [WindLayer] {
        self.layers
    }
    /// Return wind in NED meters per second at a height above ground.
    ///
    /// North and east are interpolated linearly and independently between
    /// the neighboring layers. Down is zero. A query below the first layer
    /// or above the last layer holds the nearest layer.
    ///
    /// # Errors
    /// Returns [WindProfileError::NonFiniteInput] for a non-finite height.
    pub fn sample_ned(&self, height_agl_m: f64) -> Result<[f64; 3], WindProfileError> {
        if !height_agl_m.is_finite() {
            return Err(WindProfileError::NonFiniteInput);
        }
        let above = self
            .layers
            .partition_point(|l| l.height_agl_m <= height_agl_m);
        let lower = self.layers[above.saturating_sub(1)];
        let upper = self.layers[above.min(self.layers.len() - 1)];
        let spacing_m = upper.height_agl_m - lower.height_agl_m;
        let t = if spacing_m > 0.0 {
            (height_agl_m - lower.height_agl_m) / spacing_m
        } else {
            0.0
        };
        let mix = |a: f64, b: f64| a * (1.0 - t) + b * t;
        Ok([
            mix(lower.north_m_s, upper.north_m_s),
            mix(lower.east_m_s, upper.east_m_s),
            0.0,
        ])
    }
}
