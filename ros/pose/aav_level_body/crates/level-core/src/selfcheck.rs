//! The IMU's self-check while the car stands (the design's D17): each still window of 30 s
//! (cut at 60 s) is judged on its own. A warning only: it never stops anything.
//!
//! | Check | WARN when |
//! |---|---|
//! | the gyro's offset (gx, gy's mean) | over 0.005 rad/s: the module zeroes their bias when still, so a mean says its still filter stopped |
//! | each axis's spread a reading | over 3 × the run's first window's; with the model's checks, over 3 × `as_found`'s density × √rate (plus the line on ax, ay) |
//! | the 10 Hz line on ax, ay | with the model's checks: over 2 × the measured size, or under 0.2 × (its source changed) |
//!
//! The window's Allan curve (gx, gy, ax, ay; `car-fit`) is kept for a screen: a window this
//! short shows only the white noise and the line's hump.

use car_fit::allan::{self, AdevOptions, Curve};

use crate::settings::ImuNoise;

/// rad/s: a still mean of gx or gy over this is a warning.
pub const MOST_OFFSET: f64 = 0.005;

/// One warning, in its own words.
#[derive(Debug, Clone, PartialEq)]
pub enum Warning {
    /// The gyro's mean while still (axis 0 = gx, 1 = gy), rad/s.
    Offset(usize, f64),
    /// An axis's spread a reading, over its limit.
    Noise(usize, f64, f64),
    /// The 10 Hz line's size (m/s²), over twice the measured.
    LineBig(f64),
    /// The 10 Hz line's size, under a fifth of the measured: its source changed.
    LineGone(f64),
}

const NAMES: [&str; 6] = ["gx", "gy", "gz", "ax", "ay", "az"];

impl std::fmt::Display for Warning {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Warning::Offset(a, v) => write!(f, "{} offset {v:.4} rad/s while still", NAMES[*a]),
            Warning::Noise(a, v, l) => write!(f, "{} spread {v:.2e} over {l:.2e}", NAMES[*a]),
            Warning::LineBig(v) => write!(f, "10 Hz line {v:.3} m/s2, over twice the measured"),
            Warning::LineGone(v) => write!(f, "10 Hz line {v:.3} m/s2, gone: its source changed"),
        }
    }
}

/// One still window's answer.
#[derive(Debug, Clone, PartialEq)]
pub struct Verdict {
    /// s: when it ended.
    pub stamp: f64,
    /// s long.
    pub seconds: f64,
    /// Hz: new values a second.
    pub rate: f64,
    /// rad/s: gx and gy's means.
    pub offset: [f64; 2],
    /// Each axis's spread a reading.
    pub spread: [f64; 6],
    /// m/s²: the 10 Hz line on ax and ay, the larger.
    pub line: f64,
    /// What it warns of; empty: all well.
    pub warnings: Vec<Warning>,
    /// The Allan curves of gx, gy, ax, ay (empty when too short).
    pub allan: Vec<Curve>,
}

/// The still windows, one after another.
#[derive(Debug, Clone)]
pub struct SelfCheck {
    noise: ImuNoise,
    model_checks: bool,
    min: f64,
    max: f64,
    window: Vec<(f64, [f64; 6])>,
    baseline: Option<[f64; 6]>,
    /// The last window's answer.
    pub last: Option<Verdict>,
}

impl SelfCheck {
    /// Windows of `min` to `max` s; `model_checks`: also against the model file's numbers
    /// (the real car's; off in the simulator, whose IMU is another).
    #[must_use]
    pub fn new(noise: ImuNoise, model_checks: bool, min: f64, max: f64) -> Self {
        SelfCheck {
            noise,
            model_checks,
            min,
            max,
            window: Vec::new(),
            baseline: None,
            last: None,
        }
    }

    /// s the car has stood so far, in this window.
    #[must_use]
    pub fn still_for(&self) -> f64 {
        match (self.window.first(), self.window.last()) {
            (Some(a), Some(b)) => b.0 - a.0,
            _ => 0.0,
        }
    }

    /// One new IMU value (gx gy gz in rad/s, ax ay az in m/s², the IMU's axes) and whether
    /// the car stands. A window that closes is judged: its verdict.
    pub fn add(&mut self, stamp: f64, still: bool, values: [f64; 6]) -> Option<Verdict> {
        if !still {
            let done = (self.still_for() >= self.min).then(|| self.judge());
            self.window.clear();
            return done.inspect(|v| self.last = Some(v.clone()));
        }
        self.window.push((stamp, values));
        if self.still_for() >= self.max {
            let v = self.judge();
            self.window.clear();
            self.last = Some(v.clone());
            return Some(v);
        }
        None
    }

    fn judge(&mut self) -> Verdict {
        let n = self.window.len() as f64;
        let seconds = self.still_for();
        let rate = if seconds > 0.0 {
            (n - 1.0) / seconds
        } else {
            0.0
        };
        let column = |i: usize| -> Vec<f64> { self.window.iter().map(|(_, v)| v[i]).collect() };
        let mean = |x: &[f64]| x.iter().sum::<f64>() / x.len().max(1) as f64;
        let spread: [f64; 6] = std::array::from_fn(|i| {
            let x = column(i);
            let m = mean(&x);
            (x.iter().map(|v| (v - m) * (v - m)).sum::<f64>() / x.len().max(1) as f64).sqrt()
        });
        let offset = [mean(&column(0)), mean(&column(1))];
        let t0 = self.window.first().map_or(0.0, |w| w.0);
        let line_on = |i: usize| -> f64 {
            // One frequency's sine against the stamps (the module's clock wanders).
            let x = column(i);
            let m = mean(&x);
            let (mut sr, mut si) = (0.0, 0.0);
            for ((t, _), v) in self.window.iter().zip(&x) {
                let (s, c) = (-2.0 * std::f64::consts::PI * 10.0 * (t - t0)).sin_cos();
                sr += (v - m) * c;
                si += (v - m) * s;
            }
            2.0 * (sr / n).hypot(si / n)
        };
        let line = line_on(3).max(line_on(4));
        let mut warnings = Vec::new();
        for (a, o) in offset.iter().enumerate() {
            if o.abs() > MOST_OFFSET {
                warnings.push(Warning::Offset(a, *o));
            }
        }
        let baseline = *self.baseline.get_or_insert(spread);
        for (a, s) in spread.iter().enumerate() {
            let mut limit = f64::INFINITY;
            if baseline[a] > 0.0 {
                limit = limit.min(3.0 * baseline[a]);
            }
            if self.model_checks && self.noise.as_found[a] > 0.0 {
                let extra = if a == 3 || a == 4 {
                    self.noise.line
                } else {
                    0.0
                };
                limit = limit.min(3.0 * self.noise.as_found[a] * rate.sqrt() + extra);
            }
            if *s > limit {
                warnings.push(Warning::Noise(a, *s, limit));
            }
        }
        if self.model_checks && self.noise.line > 0.0 {
            if line > 2.0 * self.noise.line {
                warnings.push(Warning::LineBig(line));
            } else if line < 0.2 * self.noise.line {
                warnings.push(Warning::LineGone(line));
            }
        }
        let options = AdevOptions {
            points: 20,
            ..AdevOptions::default()
        };
        let allan = if rate > 0.0 {
            [0, 1, 3, 4]
                .iter()
                .filter_map(|i| allan::adev(&column(*i), rate, &options).ok())
                .collect()
        } else {
            Vec::new()
        };
        Verdict {
            stamp: self.window.last().map_or(0.0, |w| w.0),
            seconds,
            rate,
            offset,
            spread,
            line,
            warnings,
            allan,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use car_fit::gauss::Gauss;

    fn noise() -> ImuNoise {
        ImuNoise {
            gyro_white: 7e-5,
            gyro_bias_walk: 2e-6,
            accel_white: 5.7e-4,
            line: 0.054,
            as_found: [0.0, 6.9e-5, 0.0, 4.5e-4, 4.9e-4, 4.6e-4],
        }
    }

    /// `seconds` still at 50 Hz: white noise of `sigma` a reading, the 10 Hz line `line`
    /// on ax and ay, gx's mean `offset`.
    fn stand(
        check: &mut SelfCheck,
        from: f64,
        seconds: f64,
        sigma: f64,
        line: f64,
        offset: f64,
    ) -> Option<Verdict> {
        let mut g = Gauss::new(3);
        let mut out = None;
        for i in 0..(seconds * 50.0) as usize {
            let t = from + i as f64 / 50.0;
            let tone = line * (2.0 * std::f64::consts::PI * 10.0 * t + 0.3).sin();
            let v = [
                offset + 0.0005 * g.normal(),
                0.0005 * g.normal(),
                0.0,
                tone + sigma * g.normal(),
                tone + sigma * g.normal(),
                9.8 + sigma * g.normal(),
            ];
            out = out.or(check.add(t, true, v));
        }
        out
    }

    #[test]
    fn a_quiet_window_with_its_line_is_well() {
        let mut c = SelfCheck::new(noise(), true, 30.0, 60.0);
        assert!(
            stand(&mut c, 0.0, 40.0, 0.003, 0.054, 0.0).is_none(),
            "under 60 s: open"
        );
        let v = c
            .add(40.1, false, [0.0; 6])
            .expect("closed when the car moves");
        assert!(v.warnings.is_empty(), "{:?}", v.warnings);
        assert!((v.line - 0.054).abs() < 0.005, "{}", v.line);
        assert_eq!(v.allan.len(), 4);
        assert!((v.rate - 50.0).abs() < 0.5);
    }

    #[test]
    fn a_gyro_offset_a_louder_axis_and_a_gone_line_are_said() {
        let mut c = SelfCheck::new(noise(), true, 30.0, 60.0);
        stand(&mut c, 0.0, 61.0, 0.003, 0.054, 0.0).expect("cut at 60 s");
        let v = stand(&mut c, 100.0, 61.0, 0.02, 0.0, 0.01).expect("cut at 60 s");
        let words: Vec<String> = v.warnings.iter().map(ToString::to_string).collect();
        assert!(words.iter().any(|w| w.contains("gx offset")), "{words:?}");
        assert!(words.iter().any(|w| w.contains("az spread")), "{words:?}");
        assert!(words.iter().any(|w| w.contains("gone")), "{words:?}");
    }

    #[test]
    fn without_the_models_checks_only_the_run_judges_itself() {
        let mut c = SelfCheck::new(noise(), false, 30.0, 60.0);
        let v = stand(&mut c, 0.0, 61.0, 0.05, 0.0, 0.0).expect("cut");
        assert!(v.warnings.is_empty(), "{:?}", v.warnings);
    }

    #[test]
    fn a_short_stop_is_not_judged() {
        let mut c = SelfCheck::new(noise(), true, 30.0, 60.0);
        stand(&mut c, 0.0, 10.0, 0.003, 0.054, 0.0);
        assert!(c.add(10.1, false, [0.0; 6]).is_none());
        assert!(c.last.is_none());
    }
}
