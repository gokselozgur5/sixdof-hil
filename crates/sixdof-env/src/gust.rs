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
