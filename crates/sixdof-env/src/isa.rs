/// Standard atmosphere conditions at a geopotential altitude.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct IsaAtmosphere {
    /// Molecular-scale temperature in kelvins.
    pub temperature_k: f64,
    /// Static pressure in pascals.
    pub pressure_pa: f64,
}

// Layer ceilings (m) and lapse rates (K/m), ordered from sea level.
const LAYERS: [(f64, f64); 7] = [
    (11_000.0, -0.0065),
    (20_000.0, 0.0),
    (32_000.0, 0.001),
    (47_000.0, 0.0028),
    (51_000.0, 0.0),
    (71_000.0, -0.0028),
    (84_852.0, -0.002),
];
const MAX_ALTITUDE_M: f64 = LAYERS[LAYERS.len() - 1].0;
const HYDROSTATIC_K_PER_M: f64 = 9.80665 * 28.9644 / 8314.32;
