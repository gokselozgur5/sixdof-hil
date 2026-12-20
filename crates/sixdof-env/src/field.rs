/// Errors from evaluating the epoch-bounded geomagnetic reference field.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FieldError {
    /// An input is NaN or infinite.
    NonFiniteInput,
    /// Latitude is outside the inclusive range [-90, 90] degrees.
    InvalidLatitude,
    /// The decimal-year epoch is outside the model's validity interval.
    UnavailableEpoch,
    /// A field component cannot be represented as a finite value.
    UnrepresentableOutput,
}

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
