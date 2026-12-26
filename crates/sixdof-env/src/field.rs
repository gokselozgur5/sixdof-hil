use std::fmt;

/// Errors from evaluating the epoch-bounded geomagnetic reference field.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FieldError {
    /// An input is NaN or infinite.
    NonFiniteInput,
    /// Latitude is outside the inclusive range [-90, 90] degrees.
    InvalidLatitude,
    /// The observation date is invalid or its epoch is outside the model's validity interval.
    UnavailableEpoch,
    /// A field component cannot be represented as a finite value.
    UnrepresentableOutput,
}

impl fmt::Display for FieldError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::NonFiniteInput => "geomagnetic position and epoch must be finite",
            Self::InvalidLatitude => "geomagnetic latitude must be within [-90, 90] degrees",
            Self::UnavailableEpoch => "date is invalid or outside the geomagnetic model epoch",
            Self::UnrepresentableOutput => "geomagnetic field is not finite",
        })
    }
}

impl std::error::Error for FieldError {}

/// Geomagnetic field in local north, east and down axes.
///
/// Intensities are nanotesla. Declination and inclination are degrees.
/// `declination_deg` is `None` when horizontal intensity is below 2000 nT,
/// so a heading is not reported from a vanishing horizontal field.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GeomagneticField {
    /// North, east and down components in nanotesla.
    pub field_ned_nt: [f64; 3],
    /// Horizontal intensity in nanotesla.
    pub horizontal_nt: f64,
    /// Total intensity in nanotesla.
    pub total_nt: f64,
    /// Inclination in degrees, positive downward.
    pub inclination_deg: f64,
    /// Declination in degrees, positive east of true north.
    pub declination_deg: Option<f64>,
}

const EPOCH_START: f64 = 2025.0;
const EPOCH_END: f64 = 2030.0;
const BLACKOUT_HORIZONTAL_NT: f64 = 2000.0;

/// Evaluate the WMM2025 field at the start of a Gregorian observation date.
///
/// Position units match [`geomagnetic_field`]. The date's decimal year is its
/// calendar year plus the fraction of that year elapsed at midnight.
///
/// # Errors
/// Returns [`FieldError::UnavailableEpoch`] for an invalid calendar date.
/// A valid date uses the same error checks as [`geomagnetic_field`].
pub fn geomagnetic_field_on_date(
    lat_deg: f64,
    lon_deg: f64,
    height_m: f64,
    year: i32,
    month: u8,
    day: u8,
) -> Result<GeomagneticField, FieldError> {
    let leap_day = u8::from(year % 4 == 0 && (year % 100 != 0 || year % 400 == 0));
    let month_lengths = [31, 28 + leap_day, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31];
    let month_index = usize::from(month.wrapping_sub(1));
    let month_length = month_lengths
        .get(month_index)
        .ok_or(FieldError::UnavailableEpoch)?;
    if !(1..=*month_length).contains(&day) {
        return Err(FieldError::UnavailableEpoch);
    }

    let elapsed_days = month_lengths[..month_index]
        .iter()
        .copied()
        .map(u16::from)
        .sum::<u16>()
        + u16::from(day - 1);
    let year_length = 365.0 + f64::from(leap_day);
    let epoch_year = f64::from(year) + f64::from(elapsed_days) / year_length;
    geomagnetic_field(lat_deg, lon_deg, height_m, epoch_year)
}

/// Evaluate the WMM2025 field at geodetic latitude and east longitude in
/// degrees, ellipsoidal height in meters, and decimal-year epoch.
///
/// # Errors
/// Rejects nonfinite inputs, latitude outside [-90, 90], epochs outside
/// [2025.0, 2030.0], and nonfinite results.
pub fn geomagnetic_field(
    lat_deg: f64,
    lon_deg: f64,
    height_m: f64,
    epoch_year: f64,
) -> Result<GeomagneticField, FieldError> {
    if ![lat_deg, lon_deg, height_m, epoch_year]
        .into_iter()
        .all(f64::is_finite)
    {
        return Err(FieldError::NonFiniteInput);
    }
    if !(-90.0..=90.0).contains(&lat_deg) {
        return Err(FieldError::InvalidLatitude);
    }
    if !(EPOCH_START..=EPOCH_END).contains(&epoch_year) {
        return Err(FieldError::UnavailableEpoch);
    }
    let lon_deg = crate::field_geo::wrap_longitude_deg(lon_deg);
    let (sin_gc, cos_gc, radius_m) = crate::field_geo::geodetic_to_geocentric(lat_deg, height_m);
    let field_ned_nt =
        crate::field_synth::synthesize_ned(lat_deg, lon_deg, sin_gc, cos_gc, radius_m, epoch_year);
    if !field_ned_nt.into_iter().all(f64::is_finite) || radius_m == 0.0 {
        return Err(FieldError::UnrepresentableOutput);
    }
    let [north_nt, east_nt, down_nt] = field_ned_nt;
    let horizontal_nt = north_nt.hypot(east_nt);
    let total_nt = horizontal_nt.hypot(down_nt);
    let inclination_deg = down_nt.atan2(horizontal_nt).to_degrees();
    let declination_deg =
        (horizontal_nt >= BLACKOUT_HORIZONTAL_NT).then_some(east_nt.atan2(north_nt).to_degrees());
    Ok(GeomagneticField {
        field_ned_nt,
        horizontal_nt,
        total_nt,
        inclination_deg,
        declination_deg,
    })
}
