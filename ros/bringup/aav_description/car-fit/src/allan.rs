//! The IMU's noise from a still recording: the overlapping Allan deviation, and white noise,
//! bias instability and bias random walk read off its curve.
//!
//! Ported from Betsi's `tools/allan_core.py` (T6.5, 17 Dec: the method and the first tool
//! are hers), number for number: `tests/vectors.rs` checks this against the Python's
//! answers, and her 12 tests are ported in `tests/allan.rs`.
//!
//! | Function | Does |
//! |---|---|
//! | [`adev`] | the overlapping Allan deviation of one axis at log-spaced taus; with `period`, only at whole multiples of a tone's period, where a steady tone adds nothing |
//! | [`fit`] | white noise, bias instability and bias random walk off the curve |
//! | [`quality`] | the recording's health: rate, stamp steps, gaps, repeated samples, exact zeros. It counts repeats; it never drops them |
//! | [`tone`] | the strongest spectral line and its share of the spread: reported, never subtracted |
//! | [`model`] | `imu_yahboom.yaml`'s measured keys from each axis's fit |
//!
//! How each number is read off the curve (IEEE Std 952-1997, annex C):
//!
//! | Number | Read |
//! |---|---|
//! | white (N) | the −½ slope's line at τ = 1 s, `σ(τ) √τ`, on the first stretch where the slope is near −½ |
//! | instability | the curve's least value ÷ 0.664, and its τ; "not reached" while the curve still falls at the longest τ |
//! | walk (K) | the +½ slope's line at τ = 3 s, `σ(τ) √(3/τ)`, on the last stretch near +½; with none, an upper bound: the least `σ(τ) √(3/τ)` |
//!
//! Units: a gyro axis in rad/s gives white noise in rad/s/√Hz and the walk in
//! rad/s²/√Hz; an accelerometer axis in m/s² gives m/s²/√Hz and m/s³/√Hz (Kalibr's terms).

use std::collections::BTreeMap;
use std::f64::consts::PI;
use std::fmt;

use crate::stats::{argmax, argmin, gradient, interp, linspace, logspace, mean, median, var};

/// The six axes, in order.
pub const AXES: [&str; 6] = ["gx", "gy", "gz", "ax", "ay", "az"];
/// How far from −½ or +½ a stretch of the curve's slope may be.
pub const SLOPE_TOL: f64 = 0.15;

/// Why the maths can't answer.
#[derive(Debug, Clone, PartialEq)]
pub enum AllanError {
    /// Fewer samples than `3 × min_clusters`.
    TooFewSamples(usize),
    /// Fewer than 3 taus left after `tau_min`.
    TooFewTaus,
}

impl fmt::Display for AllanError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            AllanError::TooFewSamples(n) => {
                write!(f, "{n} samples: too few for an Allan deviation")
            }
            AllanError::TooFewTaus => write!(f, "too few taus left to fit"),
        }
    }
}

impl std::error::Error for AllanError {}

/// One axis's Allan curve.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Curve {
    /// s.
    pub taus: Vec<f64>,
    /// σ(τ), in the samples' units.
    pub devs: Vec<f64>,
    /// Each point's 1-σ uncertainty: σ / √(2 (N/m − 1)).
    pub errs: Vec<f64>,
}

/// How [`adev`] picks its taus.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AdevOptions {
    /// How many log-spaced taus to try (fewer after rounding to whole samples).
    pub points: usize,
    /// The longest tau keeps at least this many clusters.
    pub min_clusters: usize,
    /// s: only taus that are whole multiples of it (a steady tone's period).
    pub period: Option<f64>,
}

impl Default for AdevOptions {
    fn default() -> Self {
        AdevOptions {
            points: 60,
            min_clusters: 9,
            period: None,
        }
    }
}

/// Round half to even, as NumPy's `round` and Python's.
fn round_even(x: f64) -> f64 {
    x.round_ties_even()
}

/// The sorted, distinct whole numbers of `values` (`np.unique(v.astype(int))`).
fn unique_ints(values: impl Iterator<Item = f64>) -> Vec<usize> {
    let mut v: Vec<usize> = values.map(|x| x.trunc().max(0.0) as usize).collect();
    v.sort_unstable();
    v.dedup();
    v
}

/// The overlapping Allan deviation of samples `x` taken at `rate` Hz.
///
/// # Errors
///
/// [`AllanError::TooFewSamples`] below `3 × min_clusters` samples.
pub fn adev(x: &[f64], rate: f64, options: &AdevOptions) -> Result<Curve, AllanError> {
    let n = x.len();
    if n < 3 * options.min_clusters {
        return Err(AllanError::TooFewSamples(n));
    }
    let mut theta = Vec::with_capacity(n + 1);
    theta.push(0.0);
    let mut sum = 0.0;
    for v in x {
        sum += v;
        theta.push(sum);
    }
    for t in &mut theta {
        *t /= rate;
    }
    let m_max = (n / options.min_clusters).max(1);
    let ms: Vec<usize> = match options.period {
        None => unique_ints(logspace(0.0, (m_max as f64).log10(), options.points).into_iter()),
        Some(period) => {
            let k_max = ((m_max as f64 / (period * rate)).trunc() as usize).max(1);
            let ks = unique_ints(logspace(0.0, (k_max as f64).log10(), options.points).into_iter());
            let mut ms: Vec<usize> = ks
                .iter()
                .map(|&k| round_even(k as f64 * period * rate).max(0.0) as usize)
                .filter(|&m| m >= 1 && m <= m_max)
                .collect();
            ms.sort_unstable();
            ms.dedup();
            ms
        }
    };
    let mut curve = Curve::default();
    for m in ms {
        let tau = m as f64 / rate;
        let count = theta.len() - 2 * m;
        let squares: f64 = (0..count)
            .map(|i| {
                let d = theta[i + 2 * m] - 2.0 * theta[i + m] + theta[i];
                d * d
            })
            .sum();
        let sigma = (squares / (2.0 * tau * tau * count as f64)).sqrt();
        curve.taus.push(tau);
        curve.devs.push(sigma);
        curve
            .errs
            .push(sigma / (2.0 * (n as f64 / m as f64 - 1.0).max(1.0)).sqrt());
    }
    Ok(curve)
}

/// The curve's local log-log slope at each point (NumPy's `gradient`).
#[must_use]
pub fn slopes(taus: &[f64], devs: &[f64]) -> Vec<f64> {
    let lt: Vec<f64> = taus.iter().map(|t| t.ln()).collect();
    let la: Vec<f64> = devs.iter().map(|a| a.ln()).collect();
    gradient(&la, &lt)
}

/// Only the first run of at least `length` true values (else the mask as it is).
fn first_run(mask: &[bool], length: usize) -> Vec<bool> {
    let mut i = 0;
    while i < mask.len() {
        if mask[i] {
            let mut j = i;
            while j < mask.len() && mask[j] {
                j += 1;
            }
            if j - i >= length {
                let mut out = vec![false; mask.len()];
                out[i..j].iter_mut().for_each(|v| *v = true);
                return out;
            }
            i = j;
        } else {
            i += 1;
        }
    }
    mask.to_vec()
}

/// How a number was read off the curve.
#[derive(Debug, Clone, PartialEq)]
pub enum Reading {
    /// On a stretch of the right slope: its taus and how many points.
    Slope {
        /// s.
        from: f64,
        /// s.
        to: f64,
        /// Points on the stretch.
        points: usize,
    },
    /// No such stretch: an upper bound, the curve at this tau.
    Bound {
        /// s.
        tau: f64,
    },
}

impl fmt::Display for Reading {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Reading::Slope { from, to, points } => {
                write!(f, "slope over tau {from:.3}-{to:.3} s ({points} points)")
            }
            Reading::Bound { tau } => write!(f, "an upper bound, the curve at tau {tau:.3} s"),
        }
    }
}

/// One axis's numbers off its curve.
#[derive(Debug, Clone, PartialEq)]
pub struct Fit {
    /// White noise, N (units/√Hz).
    pub white: f64,
    /// Whether a clean −½ stretch was found (else `white` is the curve at τ = 1 s, a bound).
    pub white_clean: bool,
    /// How `white` was read.
    pub white_from: Reading,
    /// Bias instability: the curve's floor ÷ 0.664.
    pub instability: f64,
    /// s: where the floor is.
    pub instability_tau: f64,
    /// Whether the curve turns up after its floor (else the floor is lower still).
    pub instability_reached: bool,
    /// Bias random walk, K (units/s/√Hz).
    pub walk: f64,
    /// Whether a +½ stretch was found (else `walk` is an upper bound).
    pub walk_reached: bool,
    /// How `walk` was read.
    pub walk_from: Reading,
    /// The slope at the longest tau.
    pub slope_last: f64,
}

/// What [`fit`] reads.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FitOptions {
    /// s: shorter taus are ignored (a module holding each value bends the curve there).
    pub tau_min: f64,
    /// s: the walk's +½ stretch only within these, if given.
    pub walk_window: (Option<f64>, Option<f64>),
    /// s: white noise looked for only up to here.
    pub white_max_tau: f64,
}

impl Default for FitOptions {
    fn default() -> Self {
        FitOptions {
            tau_min: 0.0,
            walk_window: (None, None),
            white_max_tau: 10.0,
        }
    }
}

/// White noise, bias instability and bias random walk off one Allan curve.
///
/// # Errors
///
/// [`AllanError::TooFewTaus`] when fewer than 3 taus are left after `tau_min`.
pub fn fit(taus: &[f64], devs: &[f64], options: &FitOptions) -> Result<Fit, AllanError> {
    let (t, a): (Vec<f64>, Vec<f64>) = taus
        .iter()
        .zip(devs)
        .filter(|(t, a)| **t >= options.tau_min && **a > 0.0)
        .map(|(t, a)| (*t, *a))
        .unzip();
    if t.len() < 3 {
        return Err(AllanError::TooFewTaus);
    }
    let s = slopes(&t, &a);
    let last = s.len() - 1;

    // White noise shows at the short taus: the FIRST stretch of −½ (a slow bump further
    // on has a falling side of −½ too, and is not white noise).
    let white_mask = first_run(
        &t.iter()
            .zip(&s)
            .map(|(t, s)| (s + 0.5).abs() <= SLOPE_TOL && *t <= options.white_max_tau)
            .collect::<Vec<_>>(),
        3,
    );
    let picked = |mask: &[bool], value: &dyn Fn(f64, f64) -> f64| -> Vec<f64> {
        t.iter()
            .zip(&a)
            .zip(mask)
            .filter(|(_, m)| **m)
            .map(|((t, a), _)| value(*t, *a))
            .collect()
    };
    let span = |mask: &[bool]| {
        let ts = picked(mask, &|t, _| t);
        Reading::Slope {
            from: ts.iter().copied().fold(f64::INFINITY, f64::min),
            to: ts.iter().copied().fold(f64::NEG_INFINITY, f64::max),
            points: ts.len(),
        }
    };
    let white_clean = white_mask.iter().any(|m| *m);
    let log_t: Vec<f64> = t.iter().map(|t| t.ln()).collect();
    let (white, white_from) = if white_clean {
        (
            median(&picked(&white_mask, &|t, a| a * t.sqrt())),
            span(&white_mask),
        )
    } else {
        (interp(0.0, &log_t, &a), Reading::Bound { tau: 1.0 })
    };

    let i = argmin(&a);
    let instability = a[i] / 0.664;
    let instability_tau = t[i];
    let instability_reached = i < last && s[last] > -SLOPE_TOL;

    let (lo, hi) = options.walk_window;
    let win: Vec<bool> = t
        .iter()
        .map(|t| lo.is_none_or(|lo| *t >= lo) && hi.is_none_or(|hi| *t <= hi))
        .collect();
    // The walk shows at the long taus: the LAST stretch of +½.
    let reversed: Vec<bool> = (0..t.len())
        .rev()
        .map(|k| win[k] && (s[k] - 0.5).abs() <= SLOPE_TOL && t[k] > t[i])
        .collect();
    let mut walk_mask = first_run(&reversed, 3);
    walk_mask.reverse();
    let (walk, walk_reached, walk_from) = if walk_mask.iter().any(|m| *m) {
        (
            median(&picked(&walk_mask, &|t, a| a * (3.0 / t).sqrt())),
            true,
            span(&walk_mask),
        )
    } else {
        // No walk seen: the tightest bound is the least σ(τ) √(3/τ), a +½ line that
        // touches the curve and never rises above it.
        let any = win.iter().any(|w| *w);
        let (tail, atail): (Vec<f64>, Vec<f64>) = t
            .iter()
            .zip(&a)
            .zip(&win)
            .filter(|(_, w)| !any || **w)
            .map(|((t, a), _)| (*t, *a))
            .unzip();
        let line: Vec<f64> = tail
            .iter()
            .zip(&atail)
            .map(|(t, a)| a * (3.0 / t).sqrt())
            .collect();
        let k = argmin(&line);
        (line[k], false, Reading::Bound { tau: tail[k] })
    };
    Ok(Fit {
        white,
        white_clean,
        white_from,
        instability,
        instability_tau,
        instability_reached,
        walk,
        walk_reached,
        walk_from,
        slope_last: s[last],
    })
}

/// The strongest line in a spectrum.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Tone {
    /// Hz.
    pub freq: f64,
    /// The sine's peak, in the samples' units.
    pub amplitude: f64,
    /// The share of the samples' variance it holds.
    pub share: f64,
    /// Its power over the spectrum's median: tens for noise, thousands for a real line.
    pub prominence: f64,
}

/// An in-place radix-2 FFT of `re`, `im` (a power of two long).
fn fft(re: &mut [f64], im: &mut [f64]) {
    let n = re.len();
    let mut j = 0;
    for i in 1..n {
        let mut bit = n >> 1;
        while j & bit != 0 {
            j ^= bit;
            bit >>= 1;
        }
        j |= bit;
        if i < j {
            re.swap(i, j);
            im.swap(i, j);
        }
    }
    let mut len = 2;
    while len <= n {
        let angle = -2.0 * PI / len as f64;
        for start in (0..n).step_by(len) {
            for k in 0..len / 2 {
                let (ws, wc) = (angle * k as f64).sin_cos();
                let (a, b) = (start + k, start + k + len / 2);
                let tr = re[b] * wc - im[b] * ws;
                let ti = re[b] * ws + im[b] * wc;
                re[b] = re[a] - tr;
                im[b] = im[a] - ti;
                re[a] += tr;
                im[a] += ti;
            }
        }
        len <<= 1;
    }
}

/// |rfft(x)|² for each bin 0..=n/2: the FFT for a power of two, else the plain sum.
fn power(x: &[f64]) -> Vec<f64> {
    let n = x.len();
    if n.is_power_of_two() {
        let mut re = x.to_vec();
        let mut im = vec![0.0; n];
        fft(&mut re, &mut im);
        (0..=n / 2).map(|k| re[k] * re[k] + im[k] * im[k]).collect()
    } else {
        (0..=n / 2)
            .map(|k| {
                let (mut sr, mut si) = (0.0, 0.0);
                for (j, v) in x.iter().enumerate() {
                    let (s, c) = (-2.0 * PI * (k * j % n) as f64 / n as f64).sin_cos();
                    sr += v * c;
                    si += v * s;
                }
                sr * sr + si * si
            })
            .collect()
    }
}

/// The strongest line in `x`'s spectrum (Welch, Hann window, `segment` samples), above
/// `floor` Hz, its frequency refined on the whole record. `stamps` (s): give them for a
/// long record, since the IMU's own clock wanders off real time.
#[must_use]
pub fn tone(x: &[f64], rate: f64, stamps: Option<&[f64]>, segment: usize, floor: f64) -> Tone {
    let m = mean(x);
    let x: Vec<f64> = x.iter().map(|v| v - m).collect();
    let seg = segment.min(x.len()).max(1);
    let k = x.len() / seg;
    // np.hanning
    let win: Vec<f64> = if seg == 1 {
        vec![1.0]
    } else {
        (0..seg)
            .map(|i| 0.5 - 0.5 * (2.0 * PI * i as f64 / (seg - 1) as f64).cos())
            .collect()
    };
    let bins = seg / 2 + 1;
    let mut spec = vec![0.0; bins];
    for j in 0..k {
        let part: Vec<f64> = x[j * seg..(j + 1) * seg]
            .iter()
            .zip(&win)
            .map(|(v, w)| v * w)
            .collect();
        for (s, p) in spec.iter_mut().zip(power(&part)) {
            *s += p;
        }
    }
    for s in &mut spec {
        *s /= k as f64;
    }
    let val = 1.0 / (seg as f64 * (1.0 / rate));
    let freqs: Vec<f64> = (0..bins).map(|i| i as f64 * val).collect();
    for (s, f) in spec.iter_mut().zip(&freqs) {
        if *f < floor {
            *s = 0.0;
        }
    }
    let i = argmax(&spec);
    let tt: Vec<f64> = match stamps {
        Some(t) => t.iter().map(|v| v - t[0]).collect(),
        None => (0..x.len()).map(|j| j as f64 / rate).collect(),
    };
    let end = tt.last().copied().unwrap_or(0.0);
    let (mut centre, mut half) = (freqs[i], rate / seg as f64);
    let best = loop {
        let grid: Vec<f64> = linspace(-half, half, 21)
            .into_iter()
            .map(|g| centre + g)
            .collect();
        let mags: Vec<f64> = grid
            .iter()
            .map(|f| {
                let (mut sr, mut si) = (0.0, 0.0);
                for (v, t) in x.iter().zip(&tt) {
                    let (s, c) = (-2.0 * PI * f * t).sin_cos();
                    sr += v * c;
                    si += v * s;
                }
                let n = x.len() as f64;
                (sr / n).hypot(si / n)
            })
            .collect();
        let j = argmax(&mags);
        centre = grid[j];
        if half / 10.0 < 0.05 / end.max(1.0 / rate) {
            break mags[j];
        }
        half /= 5.0;
    };
    let amp = 2.0 * best;
    let variance = var(&x);
    let positive: Vec<f64> = spec.iter().copied().filter(|s| *s > 0.0).collect();
    let med = if positive.is_empty() {
        0.0
    } else {
        median(&positive)
    };
    Tone {
        freq: centre,
        amplitude: amp,
        share: if variance > 0.0 {
            (amp * amp / 2.0) / variance
        } else {
            0.0
        },
        prominence: if med > 0.0 { spec[i] / med } else { 0.0 },
    }
}

/// The lengths of runs of identical consecutive rows (all axes equal).
#[must_use]
pub fn runs(rows: &[[f64; 6]]) -> Vec<usize> {
    let mut lengths = Vec::new();
    let mut k = 1;
    for pair in rows.windows(2) {
        if pair[0] == pair[1] {
            k += 1;
        } else {
            lengths.push(k);
            k = 1;
        }
    }
    lengths.push(k);
    lengths
}

/// A recording's health. Nothing is removed.
#[derive(Debug, Clone, PartialEq)]
pub struct Quality {
    /// How many readings.
    pub samples: usize,
    /// s from the first stamp to the last.
    pub seconds: f64,
    /// Hz: readings a second.
    pub rate: f64,
    /// s: the median step between stamps.
    pub step_median: f64,
    /// s.
    pub step_min: f64,
    /// s.
    pub step_max: f64,
    /// Stamps not after the one before.
    pub non_increasing: usize,
    /// Steps longer than the gap.
    pub gaps: usize,
    /// Readings the expected rate says are missing.
    pub missing: usize,
    /// Rows with a NaN or an infinity.
    pub not_finite: usize,
    /// Runs of identical rows: new values.
    pub new_values: usize,
    /// Hz: new values a second.
    pub new_rate: f64,
    /// How many runs of each length.
    pub runs: BTreeMap<usize, usize>,
    /// Whether the module holds each value for several readings.
    pub held: bool,
    /// Each axis's share of exact zeros.
    pub zeros: [f64; 6],
    /// Each axis's spread (the finite rows).
    pub spread: [f64; 6],
    /// Each axis's mean (the finite rows).
    pub mean: [f64; 6],
    /// The axes the module zeroes when still (mostly zeros, or no spread).
    pub suppressed: Vec<&'static str>,
}

/// The recording's health. `t`: stamps (s); `rows`: (gx, gy, gz, ax, ay, az).
/// `expect_rate` (Hz) for the missing count; a step over `gap` (s) is a gap.
#[must_use]
pub fn quality(t: &[f64], rows: &[[f64; 6]], expect_rate: f64, gap: f64) -> Quality {
    let n = t.len();
    let span = if n > 0 { t[n - 1] - t[0] } else { 0.0 };
    let dt: Vec<f64> = t.windows(2).map(|w| w[1] - w[0]).collect();
    let lengths = runs(rows);
    let mut hist = BTreeMap::new();
    for k in &lengths {
        *hist.entry(*k).or_insert(0) += 1;
    }
    let rate = if span > 0.0 {
        (n as f64 - 1.0) / span
    } else {
        f64::NAN
    };
    let new_rate = if span > 0.0 {
        lengths.len() as f64 / span
    } else {
        f64::NAN
    };
    let finite: Vec<&[f64; 6]> = rows
        .iter()
        .filter(|r| r.iter().all(|v| v.is_finite()))
        .collect();
    let column = |i: usize| -> Vec<f64> { finite.iter().map(|r| r[i]).collect() };
    let zeros = std::array::from_fn(|i| {
        rows.iter().filter(|r| r[i] == 0.0).count() as f64 / rows.len() as f64
    });
    let spread: [f64; 6] = std::array::from_fn(|i| var(&column(i)).sqrt());
    let means = std::array::from_fn(|i| mean(&column(i)));
    let suppressed = AXES
        .iter()
        .enumerate()
        .filter(|(i, _)| zeros[*i] > 0.5 || spread[*i] == 0.0)
        .map(|(_, a)| *a)
        .collect();
    let expected = round_even(span * expect_rate) as i64 + 1;
    Quality {
        samples: n,
        seconds: span,
        rate,
        step_median: median(&dt),
        step_min: dt.iter().copied().fold(f64::INFINITY, f64::min),
        step_max: dt.iter().copied().fold(f64::NEG_INFINITY, f64::max),
        non_increasing: dt.iter().filter(|d| **d <= 0.0).count(),
        gaps: dt.iter().filter(|d| **d > gap).count(),
        missing: usize::try_from((expected - n as i64).max(0)).unwrap_or(0),
        not_finite: n - finite.len(),
        new_values: lengths.len(),
        new_rate,
        runs: hist,
        held: new_rate < 0.5 * rate,
        zeros,
        spread,
        mean: means,
        suppressed,
    }
}

/// Roll and pitch (rad) of the measured gravity, and its length (m/s²).
#[must_use]
pub fn tilt(mean_accel: [f64; 3]) -> (f64, f64, f64) {
    let [ax, ay, az] = mean_accel;
    let g = (ax * ax + ay * ay + az * az).sqrt();
    (ay.atan2(az), (-ax).atan2(ay.hypot(az)), g)
}

/// One sensor's numbers for its model file.
#[derive(Debug, Clone, PartialEq)]
pub struct SensorModel {
    /// The worst white noise of the axes used.
    pub white: f64,
    /// The worst walk of the axes used.
    pub bias_walk: f64,
    /// Which axes, and what was left out or is a bound, in words.
    pub notes: String,
}

/// `imu_yahboom.yaml`'s measured keys.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Model {
    /// None: every gyro axis suppressed or missing.
    pub gyro: Option<SensorModel>,
    /// None: every accelerometer axis suppressed or missing.
    pub accel: Option<SensorModel>,
}

/// The model file's numbers from each axis's fit: each the worst axis of its sensor,
/// leaving out suppressed axes, and a white noise with no clean stretch while another axis
/// has one. A walk not reached is an upper bound, said so in the notes.
#[must_use]
pub fn model(fits: &BTreeMap<&str, Fit>, suppressed: &[&str]) -> Model {
    let sensor = |axes: &[&str]| -> Option<SensorModel> {
        let used: Vec<&str> = axes
            .iter()
            .copied()
            .filter(|a| fits.contains_key(a) && !suppressed.contains(a))
            .collect();
        if used.is_empty() {
            return None;
        }
        let get = |a: &str| &fits[a];
        let mut clean: Vec<&str> = used
            .iter()
            .copied()
            .filter(|a| get(a).white_clean)
            .collect();
        if clean.is_empty() {
            clean.clone_from(&used);
        }
        let white = clean
            .iter()
            .map(|a| get(a).white)
            .fold(f64::NEG_INFINITY, f64::max);
        let bias_walk = used
            .iter()
            .map(|a| get(a).walk)
            .fold(f64::NEG_INFINITY, f64::max);
        let bound: Vec<&str> = used
            .iter()
            .copied()
            .filter(|a| !get(a).walk_reached)
            .collect();
        let unclean: Vec<&str> = used
            .iter()
            .copied()
            .filter(|a| !clean.contains(a))
            .collect();
        let mut notes = format!("axes {}", used.join(", "));
        if !unclean.is_empty() {
            notes += &format!("; white without {} (no clean stretch)", unclean.join(", "));
        }
        if !bound.is_empty() {
            notes += &format!("; walk an upper bound on {}", bound.join(", "));
        }
        Some(SensorModel {
            white,
            bias_walk,
            notes,
        })
    };
    Model {
        gyro: sensor(&AXES[..3]),
        accel: sensor(&AXES[3..]),
    }
}

/// The size of one frequency's sine in `x` (Goertzel's single bin, any frequency): its
/// peak, in `x`'s units. For the 10 Hz line in a still window, without a whole spectrum.
#[must_use]
pub fn line_size(x: &[f64], rate: f64, freq: f64) -> f64 {
    if x.is_empty() {
        return 0.0;
    }
    let m = mean(x);
    let (mut sr, mut si) = (0.0, 0.0);
    for (j, v) in x.iter().enumerate() {
        let (s, c) = (-2.0 * PI * freq * j as f64 / rate).sin_cos();
        sr += (v - m) * c;
        si += (v - m) * s;
    }
    2.0 * (sr / x.len() as f64).hypot(si / x.len() as f64)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fft_matches_the_plain_sum() {
        let x: Vec<f64> = (0..64).map(|i| f64::from(i * 7 % 13).sin()).collect();
        let fast = power(&x);
        let mut odd = x.clone();
        odd.push(0.5);
        let slow: Vec<f64> = (0..=32)
            .map(|k| {
                let (mut sr, mut si) = (0.0, 0.0);
                for (j, v) in x.iter().enumerate() {
                    let (s, c) = (-2.0 * PI * (k * j) as f64 / 64.0).sin_cos();
                    sr += v * c;
                    si += v * s;
                }
                sr * sr + si * si
            })
            .collect();
        for (a, b) in fast.iter().zip(&slow) {
            assert!((a - b).abs() < 1e-9 * b.max(1.0), "{a} {b}");
        }
        assert_eq!(power(&odd).len(), 33);
    }

    #[test]
    fn a_line_is_sized() {
        let x: Vec<f64> = (0..2000)
            .map(|j| 0.05 * (2.0 * PI * 10.0 * f64::from(j) / 200.0 + 0.4).sin() + 1.0)
            .collect();
        assert!((line_size(&x, 200.0, 10.0) - 0.05).abs() < 1e-6);
        assert!(line_size(&x, 200.0, 7.0) < 1e-3);
    }
}
