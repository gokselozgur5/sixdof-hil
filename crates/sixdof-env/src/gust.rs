use crate::noise::Noise;

#[derive(Clone, Copy, Debug, Default)]
struct PoleState {
    input: f64,
    output: f64,
}

impl PoleState {
    fn step(&mut self, input: f64, feed: f64, pole: f64) -> f64 {
        let output = pole * self.output + feed * input + feed * self.input;
        *self = Self { input, output };
        output
    }
}

#[derive(Clone, Copy, Debug)]
struct Axis {
    feed: f64,
    pole: f64,
    gain: f64,
    first: PoleState,
    second: PoleState,
}

impl Axis {
    fn new(ratio: f64, sigma: f64, longitudinal: bool) -> Option<Self> {
        let feed = ratio / (1.0 + ratio);
        let pole = 1.0 - 2.0 * feed;
        let gain = sigma / ratio.sqrt() * if longitudinal { 1.0 } else { 0.5_f64.sqrt() };
        (pole.abs() < 1.0 && gain.is_finite()).then_some(Self {
            feed,
            pole,
            gain,
            first: PoleState::default(),
            second: PoleState::default(),
        })
    }

    fn step(&mut self, noise: f64, longitudinal: bool) -> f64 {
        let first = self.first.step(noise, self.feed, self.pole);
        if longitudinal {
            return self.gain * first;
        }
        let second = self.second.step(first, self.feed, self.pole);
        let sqrt_three = 3.0_f64.sqrt();
        self.gain * (sqrt_three * first + (1.0 - sqrt_three) * second)
    }
}

/// Errors configuring or advancing a Dryden gust filter.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GustError {
    /// The configured step is zero or the supplied step differs from it.
    InvalidTimeStep,
    /// Physical inputs are invalid or their discrete coefficients are unusable.
    InvalidParameters,
    /// A gust component overflowed.
    NonFiniteOutput,
}

impl std::fmt::Display for GustError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            Self::InvalidTimeStep => "gust time step must be nonzero and match the configured step",
            Self::InvalidParameters => "gust inputs or filter coefficients are unusable",
            Self::NonFiniteOutput => "gust output is not finite",
        })
    }
}

impl std::error::Error for GustError {}

/// Seeded Dryden gust filter for offline simulation.
///
/// With `tau = length / speed` and `P(s) = 1 / (1 + tau * s)`,
/// the continuous shaping is `sigma * sqrt(2 * tau) * P` longitudinally
/// and `sigma * sqrt(tau) * (sqrt(3) * P + (1 - sqrt(3)) * P^2)`
/// laterally and vertically. Each pole uses the bilinear transform and
/// the gain includes `1 / sqrt(dt)` for unit-variance discrete noise.
/// This discretization approximates the continuous spectrum as the step
/// gets small relative to the turbulence timescales.
#[derive(Clone, Debug)]
pub struct DrydenGust {
    dt_ns: u64,
    axes: [Axis; 3],
    noise: Noise,
}

impl DrydenGust {
    /// Configures three gust axes at a fixed step in nanoseconds.
    ///
    /// Speed and standard deviations are in meters per second and lengths
    /// are in meters. Speed and each length must be positive and finite.
    /// Standard deviations must be finite and nonnegative.
    ///
    /// # Errors
    ///
    /// Returns [GustError::InvalidTimeStep] for a zero step and
    /// [GustError::InvalidParameters] for invalid physical inputs, poles
    /// rounded to the stability boundary, or non-finite coefficients.
    pub fn new(
        dt_ns: u64,
        speed: f64,
        lengths: [f64; 3],
        sigma: [f64; 3],
        seed: u64,
    ) -> Result<Self, GustError> {
        if dt_ns == 0 {
            return Err(GustError::InvalidTimeStep);
        }
        if !speed.is_finite() || speed <= 0.0 {
            return Err(GustError::InvalidParameters);
        }
        let axis = |i: usize| {
            let (length, intensity) = (lengths[i], sigma[i]);
            if !length.is_finite() || length <= 0.0 || !intensity.is_finite() || intensity < 0.0 {
                return Err(GustError::InvalidParameters);
            }
            let ratio = (dt_ns as f64 * 0.5e-9) * (speed / length);
            Axis::new(ratio, intensity, i == 0).ok_or(GustError::InvalidParameters)
        };
        Ok(Self {
            dt_ns,
            axes: [axis(0)?, axis(1)?, axis(2)?],
            noise: Noise(seed),
        })
    }
}

impl DrydenGust {
    /// Advances one tick and returns longitudinal, lateral and vertical gust
    /// components in meters per second.
    ///
    /// A mismatched simulation step or non-finite result leaves the filter
    /// and its noise sequence unchanged.
    pub fn step(&mut self, dt_ns: u64) -> Result<[f64; 3], GustError> {
        if dt_ns != self.dt_ns {
            return Err(GustError::InvalidTimeStep);
        }
        let mut axes = self.axes;
        let mut noise = self.noise;
        let gust = std::array::from_fn(|i| axes[i].step(noise.sample(), i == 0));
        if !gust.into_iter().all(f64::is_finite) {
            return Err(GustError::NonFiniteOutput);
        }
        self.axes = axes;
        self.noise = noise;
        Ok(gust)
    }

    /// Clears filter history and restarts the noise sequence from `seed`.
    pub fn reset(&mut self, seed: u64) {
        for axis in &mut self.axes {
            axis.first = PoleState::default();
            axis.second = PoleState::default();
        }
        self.noise = Noise(seed);
    }
}
