//! The body on springs fitted from a recorded drive: each spring's frequency and damping
//! (`tools/fit_springs.py`, ported number for number; `tests/vectors.rs` checks it).
//!
//! The body's pitch and roll answer the car's acceleration as spring-dampers
//! (`car-model` `springs.rs`):
//!
//! | Motion | Equation |
//! |---|---|
//! | pitch | θ'' + 2ζω θ' + ω² θ = −(h / r²) a, a = forward acceleration |
//! | roll | φ'' + 2ζω φ' + ω² φ = +(h / r²) a_y, a_y = speed × yaw rate |
//! | mast | δ'' + 2ζω δ' + ω² δ = −θ'' − a / L (the IMU on a mast) |
//!
//! [`fit`] finds the steps in the push (a hard stop, a step steer), fits the body by least
//! squares on the rates smoothed over a mast's swing, then the body and its mast together
//! by Nelder-Mead on the step responses themselves. Heave needs the ground's own rise: not
//! fitted here.

use std::f64::consts::PI;
use std::fmt;

use crate::steps;

/// s of samples before each step in the push.
pub const WINDOW_BEFORE: f64 = 0.3;
/// s after it: a 1-2 Hz body settles in that.
pub const WINDOW_AFTER: f64 = 3.0;
/// m/s²: a smaller jump in the push is not a step.
pub const LEAST_PUSH: f64 = 0.5;
/// s: the body's rates averaged over this, a mast's swing or so.
pub const MAST_SMOOTH: f64 = 0.12;

/// Why a spring is missing or doubtful.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Doubt {
    /// The least-squares system was singular.
    NoSwing,
    /// The fitted angle term doesn't pull back: no spring.
    NoSpring,
    /// The mast explained little: the body alone fits.
    NoMast,
}

impl fmt::Display for Doubt {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Doubt::NoSwing => "the samples hold no swing to fit",
            Doubt::NoSpring => "no spring: the angle does not pull back",
            Doubt::NoMast => "no mast seen: the body alone fits",
        })
    }
}

/// One fitted spring: what `vehicle.yaml`'s `body_springs:` takes, and how well it fits.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Spring {
    /// Hz.
    pub frequency: f64,
    /// ζ.
    pub damping: f64,
    /// h / r² (1/m) for the body; 1 / L for a mast.
    pub gain: f64,
    /// How many steps it was fitted on.
    pub steps: usize,
    /// rad/s² (least squares) or rad/s (the responses): what the fit leaves unexplained.
    pub rms: f64,
    /// Why it is missing or doubtful.
    pub doubt: Option<Doubt>,
}

impl Spring {
    fn doubtful(steps: usize, gain: f64, rms: f64, doubt: Doubt) -> Self {
        Spring {
            frequency: 0.0,
            damping: 0.0,
            gain,
            steps,
            rms,
            doubt: Some(doubt),
        }
    }

    /// r (m) from h / r², or None when the gain says nothing.
    #[must_use]
    pub fn gyration(&self, cg_height: f64) -> Option<f64> {
        (self.gain > 0.0 && cg_height > 0.0).then(|| (cg_height / self.gain).sqrt())
    }
}

/// The whole drive's answer.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Fit {
    /// The body's pitch; None with no step in its push.
    pub pitch: Option<Spring>,
    /// The body's roll.
    pub roll: Option<Spring>,
    /// The mast's pitch swing.
    pub mast_pitch: Option<Spring>,
    /// The mast's roll swing.
    pub mast_roll: Option<Spring>,
}

/// A centred running mean over `n` samples (n ≤ 1: the values as they are).
#[must_use]
pub fn smooth(values: &[f64], n: usize) -> Vec<f64> {
    if n <= 1 {
        return values.to_vec();
    }
    let half = n / 2;
    let mut sums = Vec::with_capacity(values.len() + 1);
    sums.push(0.0);
    for v in values {
        sums.push(sums[sums.len() - 1] + v);
    }
    (0..values.len())
        .map(|i| {
            let lo = i.saturating_sub(half);
            let hi = (i + half + 1).min(values.len());
            (sums[hi] - sums[lo]) / (hi - lo) as f64
        })
        .collect()
}

/// d(values)/dt by central differences (one-sided at the ends).
#[must_use]
pub fn derivative(t: &[f64], values: &[f64]) -> Vec<f64> {
    let n = values.len();
    if n < 2 {
        return vec![0.0; n];
    }
    (0..n)
        .map(|i| {
            let lo = i.saturating_sub(1);
            let hi = (i + 1).min(n - 1);
            (values[hi] - values[lo]) / (t[hi] - t[lo])
        })
        .collect()
}

/// x with a x = b (Gaussian elimination, partial pivoting); None if singular.
#[must_use]
pub fn solve(a: &[Vec<f64>], b: &[f64]) -> Option<Vec<f64>> {
    let n = b.len();
    let mut m: Vec<Vec<f64>> = a
        .iter()
        .zip(b)
        .map(|(row, v)| {
            let mut r = row.clone();
            r.push(*v);
            r
        })
        .collect();
    for col in 0..n {
        // Python's max(): the first of the largest.
        let mut pivot = col;
        for r in col + 1..n {
            if m[r][col].abs() > m[pivot][col].abs() {
                pivot = r;
            }
        }
        if m[pivot][col].abs() < 1e-12 {
            return None;
        }
        m.swap(col, pivot);
        for r in 0..n {
            if r != col {
                let k = m[r][col] / m[col][col];
                let row = m[col].clone();
                for (x, y) in m[r].iter_mut().zip(&row) {
                    *x -= k * y;
                }
            }
        }
    }
    Some((0..n).map(|i| m[i][n] / m[i][i]).collect())
}

/// The x that best fits rows x = y (the normal equations).
#[must_use]
pub fn least_squares(rows: &[Vec<f64>], y: &[f64]) -> Option<Vec<f64>> {
    let k = rows.first()?.len();
    let ata: Vec<Vec<f64>> = (0..k)
        .map(|i| {
            (0..k)
                .map(|j| rows.iter().map(|r| r[i] * r[j]).sum())
                .collect()
        })
        .collect();
    let aty: Vec<f64> = (0..k)
        .map(|i| rows.iter().zip(y).map(|(r, v)| r[i] * v).sum())
        .collect();
    solve(&ata, &aty)
}

/// The sample ranges round each step in the push.
#[must_use]
pub fn windows(t: &[f64], push: &[f64]) -> Vec<std::ops::Range<usize>> {
    let mut out: Vec<std::ops::Range<usize>> = Vec::new();
    for step in steps::steps(push, LEAST_PUSH) {
        let at = t[step.first];
        let mut lo = t.iter().position(|x| *x >= at - WINDOW_BEFORE).unwrap_or(0);
        let hi = t
            .iter()
            .position(|x| *x > at + WINDOW_AFTER)
            .unwrap_or(t.len());
        if let Some(last) = out.last() {
            if lo < last.end {
                lo = last.end;
            }
        }
        if hi > lo + 10 {
            out.push(lo..hi);
        }
    }
    out
}

/// Fit x'' = c1 x' + c2 x + c3 push (+ c4 extra) round the push's steps.
///
/// `rate` is x' (rad/s). x is the rate summed within each step's window, plus one unknown
/// start a window. The spring has frequency √(−c2) / 2π, damping −c1 / (2ω), gain c3.
/// None with no steps.
#[must_use]
pub fn fit_spring(
    t: &[f64],
    rate: &[f64],
    push: &[f64],
    extra: Option<&[f64]>,
    spans: Option<&[std::ops::Range<usize>]>,
) -> Option<Spring> {
    let found;
    let spans = match spans {
        Some(s) => s,
        None => {
            found = windows(t, push);
            &found
        }
    };
    if spans.is_empty() {
        return None;
    }
    let accel = derivative(t, rate);
    let (mut rows, mut y) = (Vec::new(), Vec::new());
    for (w, span) in spans.iter().enumerate() {
        let mut angle = 0.0;
        for i in span.clone() {
            if i > span.start {
                angle += 0.5 * (rate[i] + rate[i - 1]) * (t[i] - t[i - 1]);
            }
            let mut row = vec![rate[i], angle, push[i]];
            if let Some(e) = extra {
                row.push(e[i]);
            }
            row.extend((0..spans.len()).map(|k| if k == w { 1.0 } else { 0.0 }));
            rows.push(row);
            y.push(accel[i]);
        }
    }
    let Some(x) = least_squares(&rows, &y) else {
        return Some(Spring::doubtful(spans.len(), 0.0, 0.0, Doubt::NoSwing));
    };
    let (c1, c2, c3) = (x[0], x[1], x[2]);
    let squares: f64 = rows
        .iter()
        .zip(&y)
        .map(|(r, v)| {
            let fitted: f64 = r.iter().zip(&x).map(|(a, b)| a * b).sum();
            (fitted - v).powi(2)
        })
        .sum();
    let rms = (squares / y.len() as f64).sqrt();
    if c2 >= 0.0 {
        return Some(Spring::doubtful(spans.len(), c3, rms, Doubt::NoSpring));
    }
    let w = (-c2).sqrt();
    Some(Spring {
        frequency: w / (2.0 * PI),
        damping: -c1 / (2.0 * w),
        gain: c3,
        steps: spans.len(),
        rms,
        doubt: None,
    })
}

/// Fit pitch, roll and the mast from one drive that starts parked.
///
/// `t` (s, evenly spaced), `gyro_x` and `gyro_y` (roll and pitch rate, rad/s), `speed`
/// (m/s), `yaw_rate` (rad/s), on one clock.
#[must_use]
pub fn fit(
    t: &[f64],
    gyro_x: &[f64],
    gyro_y: &[f64],
    speed: &[f64],
    yaw_rate: &[f64],
    mast_smooth: f64,
) -> Fit {
    let dt = if t.len() > 1 {
        (t[t.len() - 1] - t[0]) / (t.len() - 1).max(1) as f64
    } else {
        0.0
    };
    let n = if dt > 0.0 {
        ((mast_smooth / dt).round_ties_even().max(1.0)) as usize
    } else {
        1
    };
    let accel = derivative(t, speed);
    let lateral: Vec<f64> = speed.iter().zip(yaw_rate).map(|(v, r)| v * r).collect();
    let mut out = Vec::new();
    for (rate, push, sign) in [(gyro_y, &accel, -1.0), (gyro_x, &lateral, 1.0)] {
        let spans = windows(t, push);
        let first = fit_spring(t, &smooth(rate, n), &smooth(push, n), None, Some(&spans));
        match first {
            Some(f) if f.frequency != 0.0 => {
                let first = Spring {
                    gain: sign * f.gain,
                    ..f
                };
                if dt > 0.0 {
                    let (body, mast) = refine(t, rate, push, sign, &spans, &first);
                    out.push((Some(body), Some(mast)));
                } else {
                    out.push((Some(first), None));
                }
            }
            other => out.push((other, None)),
        }
    }
    Fit {
        pitch: out[0].0,
        mast_pitch: out[0].1,
        roll: out[1].0,
        mast_roll: out[1].1,
    }
}

/// s: the speed (and the rate) averaged over this, centred, for each axis: pitch's push is
/// the speed's derivative, so it needs the longer average; roll's only multiplies it.
pub const SPEED_SMOOTH: [f64; 2] = [0.4, 0.2];
/// m/s: slower is standing (the IMU's bias is its mean then, once [`SETTLED`]).
pub const STANDING: f64 = 0.05;
/// s standing before the body has stopped swinging.
pub const SETTLED: f64 = 1.5;

/// s: the body's delays tried, 0 to this, every [`DELAY_STEP`]; then the best refined
/// between its neighbours.
pub const MOST_DELAY: f64 = 0.25;
/// s.
pub const DELAY_STEP: f64 = 0.01;

/// Which way the body moves.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Axis {
    /// Nose up and down: the IMU's y rate, pushed by the forward acceleration.
    Pitch,
    /// Side to side: the IMU's x rate, pushed by speed × yaw rate.
    Roll,
}

impl Axis {
    /// Its name in `vehicle.yaml`'s `body_springs:`.
    #[must_use]
    pub fn name(self) -> &'static str {
        match self {
            Self::Pitch => "pitch",
            Self::Roll => "roll",
        }
    }

    /// From its name.
    #[must_use]
    pub fn parse(s: &str) -> Option<Self> {
        [Self::Pitch, Self::Roll]
            .into_iter()
            .find(|a| a.name() == s)
    }

    /// The push's sign in the spring's equation (`car-model`: pitch −, roll +).
    #[must_use]
    pub fn sign(self) -> f64 {
        match self {
            Self::Pitch => -1.0,
            Self::Roll => 1.0,
        }
    }

    /// The IMU's rate about this axis and its push, from a drive. The rate less its bias
    /// (its mean while the car stands, under [`STANDING`], [`SETTLED`]); the speed and the rate both
    /// averaged over [`SPEED_SMOOTH`], centred: a wheel encoder counts whole edges, so its
    /// speed jumps a step at a time (Ravensim's measured wheels, 0.09 m/s and more at
    /// 2.5 m/s), and its derivative would be spikes, not the push.
    #[must_use]
    pub fn signals(self, d: &Drive) -> (Vec<f64>, Vec<f64>) {
        let dt = if d.t.len() > 1 {
            (d.t[d.t.len() - 1] - d.t[0]) / (d.t.len() - 1) as f64
        } else {
            0.0
        };
        let window = match self {
            Self::Pitch => SPEED_SMOOTH[0],
            Self::Roll => SPEED_SMOOTH[1],
        };
        let n = if dt > 0.0 {
            ((window / dt).round_ties_even().max(1.0)) as usize
        } else {
            1
        };
        let speed = smooth(&d.speed, n);
        let raw = match self {
            Self::Pitch => &d.gyro_y,
            Self::Roll => &d.gyro_x,
        };
        // Standing, and settled: the body rings on for a while after a stop.
        let mut since: Option<f64> = None;
        let still: Vec<f64> = raw
            .iter()
            .zip(&d.speed)
            .zip(&d.t)
            .filter_map(|((r, v), t)| {
                if v.abs() >= STANDING {
                    since = None;
                    return None;
                }
                let from = *since.get_or_insert(*t);
                (t - from >= SETTLED).then_some(*r)
            })
            .collect();
        let bias = if still.is_empty() {
            0.0
        } else {
            still.iter().sum::<f64>() / still.len() as f64
        };
        // The rate through the same average as the speed: the body and its mast are
        // linear, so the averaged push still gives exactly the averaged rate.
        let rate = smooth(&raw.iter().map(|r| r - bias).collect::<Vec<_>>(), n);
        match self {
            Self::Pitch => (rate, derivative(&d.t, &speed)),
            // The product averaged, as the rate is: the same filter on both sides.
            Self::Roll => (
                rate,
                smooth(
                    &d.speed
                        .iter()
                        .zip(&d.yaw_rate)
                        .map(|(v, r)| v * r)
                        .collect::<Vec<_>>(),
                    n,
                ),
            ),
        }
    }
}

/// One motion fitted with its delay: the body, its mast, the delay, and how well.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Motion {
    /// The body's spring (`gain` h / r²).
    pub body: Spring,
    /// The mast's (frequency 0: none seen).
    pub mast: Spring,
    /// s: from the push to the body.
    pub delay: f64,
    /// rad/s: the RMS of the IMU's rate round the steps, what the fit had to explain.
    pub spread: f64,
}

impl Motion {
    /// The model's parameters.
    #[must_use]
    pub fn params(&self) -> Params {
        [
            self.body.frequency,
            self.body.damping,
            self.body.gain,
            self.mast.frequency,
            self.mast.damping,
            self.mast.gain,
        ]
    }

    /// The residual over the signal's spread: 0 explains everything.
    #[must_use]
    pub fn residual(&self) -> f64 {
        if self.spread > 0.0 {
            self.body.rms / self.spread
        } else {
            f64::INFINITY
        }
    }
}

/// The RMS of `rate` round the steps (about zero: the body at rest reads zero).
fn spread_of(rate: &[f64], spans: &[std::ops::Range<usize>]) -> f64 {
    let seen: Vec<f64> = spans
        .iter()
        .flat_map(|s| rate[s.clone()].to_vec())
        .collect();
    let n = seen.len().max(1) as f64;
    (seen.iter().map(|v| v * v).sum::<f64>() / n).sqrt()
}

/// The RMS gap round the push's steps between the IMU's `rate` and the model with `p`
/// and `delay` replaying the push (sim against real for the body). None without steps.
#[must_use]
pub fn gap(
    t: &[f64],
    rate: &[f64],
    push: &[f64],
    axis: Axis,
    p: &Params,
    delay: f64,
) -> Option<f64> {
    let spans = windows(t, push);
    if spans.is_empty() || t.len() < 2 {
        return None;
    }
    let model = response_delayed(t, push, axis.sign(), p, delay);
    let seen: Vec<usize> = spans.iter().flat_map(Clone::clone).collect();
    let n = seen.len().max(1) as f64;
    Some(
        (seen
            .iter()
            .map(|&i| (rate[i] - model[i]).powi(2))
            .sum::<f64>()
            / n)
            .sqrt(),
    )
}

/// The body at `frequency`, `damping` and `delay` on its `mast` (Hz, ζ, 1 / L; held), its
/// gain the least-squares one (the IMU's rate is the gain times one response plus the
/// mast's own answer to the push): (the cost, the gain).
fn body_on_mast(
    t: &[f64],
    rate: &[f64],
    push: &[f64],
    sign: f64,
    seen: &[usize],
    guess: (f64, f64, f64),
    mast: [f64; 3],
) -> (f64, f64) {
    let (frequency, damping, delay) = guess;
    let [fm, zm, inv_l] = mast;
    let with = |gain: f64| {
        response_delayed(
            t,
            push,
            sign,
            &[frequency, damping, gain, fm, zm, inv_l],
            delay,
        )
    };
    let (one, none) = (with(1.0), with(0.0));
    let (uy, uu) = seen.iter().fold((0.0, 0.0), |(a, b), &i| {
        let u = one[i] - none[i];
        (a + u * (rate[i] - none[i]), b + u * u)
    });
    if uu <= 0.0 {
        return (f64::INFINITY, 0.0);
    }
    let gain = uy / uu;
    let cost = seen
        .iter()
        .map(|&i| (rate[i] - none[i] - gain * (one[i] - none[i])).powi(2))
        .sum();
    (if gain > 0.0 { cost } else { f64::INFINITY }, gain)
}

/// One motion from one drive, its delay too, the IMU's `mast` held (Hz, ζ, 1 / L: the
/// vehicle file's; zeros: none). The averages the push needs (`Axis::signals`) leave too
/// little of a mast's 8 Hz to fit it. The body on a grid of frequencies, dampings and
/// delays (its gain by least squares at each), then Nelder-Mead from the best, at it and
/// the delays beside it, and the best between them. None with no step in its push, or no
/// spring (no grid point whose gain pulls the right way).
#[must_use]
pub fn fit_motion(d: &Drive, axis: Axis, mast: [f64; 3]) -> Option<Motion> {
    let t = &d.t;
    if t.len() < 3 || t[t.len() - 1] <= t[0] {
        return None;
    }
    let (rate, push) = axis.signals(d);
    let spans = windows(t, &push);
    let mut seen: Vec<usize> = spans.iter().flat_map(Clone::clone).collect();
    seen.sort_unstable();
    seen.dedup();
    if seen.is_empty() {
        return None;
    }
    let sign = axis.sign();
    let delays: Vec<f64> = (0..)
        .map(|k: u32| DELAY_STEP * f64::from(k))
        .take_while(|x| *x <= MOST_DELAY + 1e-9)
        .collect();
    let mut best: Option<(f64, f64, f64, f64)> = None;
    for &delay in &delays {
        for f in (3..=20).map(|k| 0.2 * f64::from(k)) {
            for z in (1..=9).map(|k| 0.1 * f64::from(k)) {
                let (cost, _) = body_on_mast(t, &rate, &push, sign, &seen, (f, z, delay), mast);
                if best.is_none_or(|b| cost < b.0) {
                    best = Some((cost, f, z, delay));
                }
            }
        }
    }
    let (cost, f0, z0, start_delay) = best?;
    if !cost.is_finite() {
        return None;
    }
    let count = seen.len() as f64;
    let at = |delay: f64| {
        let delay = delay.max(0.0);
        let cost = |p: &[f64]| -> f64 {
            if p[0] <= 0.05 || !(0.0 < p[1] && p[1] < 3.0) {
                return f64::INFINITY;
            }
            body_on_mast(t, &rate, &push, sign, &seen, (p[0], p[1], delay), mast).0
        };
        let p = nelder_mead(&cost, &[f0, z0], 400, 1e-10);
        let (c, gain) = body_on_mast(t, &rate, &push, sign, &seen, (p[0], p[1], delay), mast);
        ((c / count).sqrt(), p[0], p[1], gain, delay)
    };
    let tried: Vec<(f64, f64, f64, f64, f64)> = (-2..=2)
        .map(|k| at(start_delay + DELAY_STEP * f64::from(k)))
        .collect();
    let i = (0..tried.len()).min_by(|a, b| tried[*a].0.total_cmp(&tried[*b].0))?;
    let mut found = tried[i];
    // Between the grid's points: the parabola through the best and its neighbours.
    if i > 0 && i + 1 < tried.len() {
        let (lo, mid, hi) = (tried[i - 1].0, tried[i].0, tried[i + 1].0);
        let (lo, mid, hi) = (lo * lo, mid * mid, hi * hi);
        let bend = lo - 2.0 * mid + hi;
        if bend > 0.0 {
            let shift = 0.5 * (lo - hi) / bend;
            let refined = at(found.4 + shift.clamp(-1.0, 1.0) * DELAY_STEP);
            if refined.0 < found.0 {
                found = refined;
            }
        }
    }
    let (rms, frequency, damping, gain, delay) = found;
    let n = spans.len();
    Some(Motion {
        body: Spring {
            frequency,
            damping,
            gain,
            steps: n,
            rms,
            doubt: None,
        },
        mast: Spring {
            frequency: mast[0],
            damping: mast[1],
            gain: mast[2],
            steps: n,
            rms,
            doubt: None,
        },
        delay,
        spread: spread_of(&rate, &spans),
    })
}

/// e^m for a small square matrix (Taylor series after scaling, then squaring).
#[must_use]
pub fn expm(m: &[Vec<f64>]) -> Vec<Vec<f64>> {
    let size = m.len();
    let norm = m
        .iter()
        .map(|row| row.iter().map(|x| x.abs()).sum::<f64>())
        .fold(f64::NEG_INFINITY, f64::max);
    let halvings: i32 = if norm > 0.0 {
        (norm.log2().ceil() as i32 + 1).max(0)
    } else {
        0
    };
    let scale = 2f64.powi(halvings);
    let a: Vec<Vec<f64>> = m
        .iter()
        .map(|row| row.iter().map(|x| x / scale).collect())
        .collect();
    let mul = |p: &[Vec<f64>], q: &[Vec<f64>]| -> Vec<Vec<f64>> {
        (0..size)
            .map(|i| {
                (0..size)
                    .map(|j| (0..size).map(|k| p[i][k] * q[k][j]).sum())
                    .collect()
            })
            .collect()
    };
    let mut result: Vec<Vec<f64>> = (0..size)
        .map(|i| (0..size).map(|j| if i == j { 1.0 } else { 0.0 }).collect())
        .collect();
    let mut term = result.clone();
    for k in 1..16 {
        term = mul(&term, &a)
            .into_iter()
            .map(|row| row.into_iter().map(|x| x / f64::from(k)).collect())
            .collect();
        result = result
            .iter()
            .zip(&term)
            .map(|(r, s)| r.iter().zip(s).map(|(x, y)| x + y).collect())
            .collect();
    }
    for _ in 0..halvings {
        result = mul(&result, &result);
    }
    result
}

/// The spring stepped exactly over `h` with its force held: (φ, γ), the next
/// (x, x') = φ (x, x') + γ f.
#[must_use]
pub fn held(frequency: f64, damping: f64, h: f64) -> ([f64; 4], [f64; 2]) {
    let w = 2.0 * PI * frequency;
    let e = expm(&[
        vec![0.0, h, 0.0],
        vec![-w * w * h, -2.0 * damping * w * h, h],
        vec![0.0, 0.0, 0.0],
    ]);
    ([e[0][0], e[0][1], e[1][0], e[1][1]], [e[0][2], e[1][2]])
}

/// The model's parameters: body Hz, ζ, h / r²; mast Hz, ζ, 1 / L.
pub type Params = [f64; 6];

/// The IMU's rate the model gives: the body's rate and its mast's, from rest.
#[must_use]
pub fn response(t: &[f64], push: &[f64], sign: f64, p: &Params) -> Vec<f64> {
    response_delayed(t, push, sign, p, 0.0)
}

/// `push` as it was `delay` s ago, between samples; before the start, its first value.
#[must_use]
pub fn delayed(t: &[f64], push: &[f64], delay: f64) -> Vec<f64> {
    if delay <= 0.0 {
        return push.to_vec();
    }
    let first = push.first().copied().unwrap_or(0.0);
    t.iter()
        .map(|&x| {
            let at = x - delay;
            let k = t.partition_point(|v| *v <= at);
            match (k.checked_sub(1), t.get(k)) {
                (None, _) => first,
                (Some(i), None) => push[i],
                (Some(i), Some(&t1)) if t1 > t[i] => {
                    push[i] + (push[k] - push[i]) * (at - t[i]) / (t1 - t[i])
                }
                (Some(i), Some(_)) => push[i],
            }
        })
        .collect()
}

/// [`response`] with the body's push `delay` s late (the tyres, the bushings: `car-model`'s
/// `Delays`). The mast feels the push itself at once, as `car-model` steps it.
#[must_use]
pub fn response_delayed(t: &[f64], push: &[f64], sign: f64, p: &Params, delay: f64) -> Vec<f64> {
    let [fb, zb, gain, fm, zm, inv_l] = *p;
    let late = delayed(t, push, delay);
    let h = (t[t.len() - 1] - t[0]) / (t.len() - 1).max(1) as f64;
    let ([b00, b01, b10, b11], [bg0, bg1]) = held(fb, zb, h);
    let wb = 2.0 * PI * fb;
    let mast = fm > 0.0;
    let ([m00, m01, m10, m11], [mg0, mg1]) = if mast {
        held(fm, zm, h)
    } else {
        ([0.0; 4], [0.0; 2])
    };
    let (mut x, mut v, mut mx, mut mv) = (0.0, 0.0, 0.0, 0.0);
    push.iter()
        .zip(&late)
        .map(|(u, l)| {
            let f = sign * gain * l;
            let body_accel = f - 2.0 * zb * wb * v - wb * wb * x;
            if mast {
                let g = -body_accel + sign * inv_l * u;
                let (nx, nv) = (m00 * mx + m01 * mv + mg0 * g, m10 * mx + m11 * mv + mg1 * g);
                mx = nx;
                mv = nv;
            }
            let (nx, nv) = (b00 * x + b01 * v + bg0 * f, b10 * x + b11 * v + bg1 * f);
            x = nx;
            v = nv;
            v + mv
        })
        .collect()
}

/// The body and its mast by least squares on the step responses: Nelder-Mead from the
/// body alone refined and the best mast on a grid. The mast's frequency is 0 (and its
/// doubt [`Doubt::NoMast`]) when it explains little.
#[must_use]
pub fn refine(
    t: &[f64],
    rate: &[f64],
    push: &[f64],
    sign: f64,
    spans: &[std::ops::Range<usize>],
    first: &Spring,
) -> (Spring, Spring) {
    refine_delayed(t, rate, push, sign, spans, first, 0.0)
}

/// [`refine`] with the body's push `delay` s late ([`response_delayed`]).
#[must_use]
pub fn refine_delayed(
    t: &[f64],
    rate: &[f64],
    push: &[f64],
    sign: f64,
    spans: &[std::ops::Range<usize>],
    first: &Spring,
    delay: f64,
) -> (Spring, Spring) {
    let mut seen: Vec<usize> = spans.iter().flat_map(Clone::clone).collect();
    seen.sort_unstable();
    seen.dedup();
    let cost = |p: &[f64]| -> f64 {
        if p[0] <= 0.05
            || !(0.0 < p[1] && p[1] < 3.0)
            || p[2] <= 0.0
            || p[3] < 0.0
            || !(0.0 <= p[4] && p[4] < 3.0)
            || p[5] < 0.0
        {
            return f64::INFINITY;
        }
        let model = response_delayed(t, push, sign, &[p[0], p[1], p[2], p[3], p[4], p[5]], delay);
        seen.iter().map(|&i| (rate[i] - model[i]).powi(2)).sum()
    };
    let with_none = |q: &[f64]| [q[0], q[1], q[2], 0.0, 0.0, 0.0];
    let body = nelder_mead(
        &|q: &[f64]| cost(&with_none(q)),
        &[first.frequency, first.damping, first.gain],
        600,
        1e-10,
    );
    let alone = cost(&with_none(&body));
    let count = seen.len().max(1) as f64;
    let body_rms = (alone / count).sqrt();
    let mut grid: Vec<Vec<f64>> = Vec::new();
    for fm in 3..21 {
        for inv_l in [0.5, 1.0, 2.0, 4.0] {
            grid.push(vec![body[0], body[1], body[2], f64::from(fm), 0.1, inv_l]);
        }
    }
    // Python's min(): the first of the least.
    let start = grid
        .iter()
        .map(|g| (cost(g), g))
        .fold(None::<(f64, &Vec<f64>)>, |best, (c, g)| match best {
            Some((b, _)) if b <= c => best,
            _ => Some((c, g)),
        })
        .map_or_else(Vec::new, |(_, g)| g.clone());
    let best = nelder_mead(&cost, &start, 600, 1e-10);
    let best_cost = cost(&best);
    let rms = (best_cost / count).sqrt();
    let nyquist = 0.5 * (t.len() - 1) as f64 / (t[t.len() - 1] - t[0]);
    let n = spans.len();
    if best_cost > 0.8 * alone || best[3] > 0.5 * nyquist {
        return (
            Spring {
                frequency: body[0],
                damping: body[1],
                gain: body[2],
                steps: n,
                rms: body_rms,
                doubt: None,
            },
            Spring::doubtful(n, 0.0, body_rms, Doubt::NoMast),
        );
    }
    (
        Spring {
            frequency: best[0],
            damping: best[1],
            gain: best[2],
            steps: n,
            rms,
            doubt: None,
        },
        Spring {
            frequency: best[3],
            damping: best[4],
            gain: best[5],
            steps: n,
            rms,
            doubt: None,
        },
    )
}

/// The point near `start` where `cost` is least (Nelder and Mead's simplex).
#[must_use]
pub fn nelder_mead(
    cost: &dyn Fn(&[f64]) -> f64,
    start: &[f64],
    steps: usize,
    tolerance: f64,
) -> Vec<f64> {
    let n = start.len();
    let mut simplex: Vec<Vec<f64>> = vec![start.to_vec()];
    for k in 0..n {
        let mut p = start.to_vec();
        p[k] = if p[k] == 0.0 { 0.05 } else { p[k] * 1.1 };
        simplex.push(p);
    }
    let mut scores: Vec<f64> = simplex.iter().map(|p| cost(p)).collect();
    for _ in 0..steps {
        // Python's sorted(): stable.
        let mut order: Vec<usize> = (0..=n).collect();
        order.sort_by(|a, b| scores[*a].total_cmp(&scores[*b]));
        simplex = order.iter().map(|&i| simplex[i].clone()).collect();
        scores = order.iter().map(|&i| scores[i]).collect();
        if (scores[n] - scores[0]).abs() <= tolerance * (scores[0].abs() + tolerance) {
            break;
        }
        let centre: Vec<f64> = (0..n)
            .map(|k| simplex[..n].iter().map(|p| p[k]).sum::<f64>() / n as f64)
            .collect();
        let worst = simplex[n].clone();
        let toward = |share: f64| -> Vec<f64> {
            centre
                .iter()
                .zip(&worst)
                .map(|(c, w)| c + share * (w - c))
                .collect()
        };
        let reflected = toward(-1.0);
        let r = cost(&reflected);
        if r < scores[0] {
            let expanded = toward(-2.0);
            let e = cost(&expanded);
            if e < r {
                simplex[n] = expanded;
                scores[n] = e;
            } else {
                simplex[n] = reflected;
                scores[n] = r;
            }
        } else if r < scores[n - 1] {
            simplex[n] = reflected;
            scores[n] = r;
        } else {
            let inside = toward(0.5);
            let c = cost(&inside);
            if c < scores[n] {
                simplex[n] = inside;
                scores[n] = c;
            } else {
                let best = simplex[0].clone();
                for p in simplex.iter_mut().skip(1) {
                    for (x, b) in p.iter_mut().zip(&best) {
                        *x = b + 0.5 * (*x - b);
                    }
                }
                for i in 1..=n {
                    scores[i] = cost(&simplex[i]);
                }
            }
        }
    }
    let i = scores
        .iter()
        .enumerate()
        .fold(
            (0, f64::INFINITY),
            |(bi, bv), (i, &v)| {
                if v < bv {
                    (i, v)
                } else {
                    (bi, bv)
                }
            },
        )
        .0;
    simplex[i].clone()
}

impl Drive {
    /// The drive with the IMU's rates turned from its mount into `base_link`: `rpy` its
    /// mount's roll, pitch and yaw (`vehicle.yaml`'s `sensors: imu_link: rpy`). Tilted
    /// 0.033 rad, the car's IMU reads 3 % of the yaw rate on its x axis, as big as the
    /// body's roll in a turn.
    #[must_use]
    pub fn levelled(&self, rpy: [f64; 3]) -> Drive {
        let (sr, cr) = rpy[0].sin_cos();
        let (sp, cp) = rpy[1].sin_cos();
        let (sy, cy) = rpy[2].sin_cos();
        // R = Rz(yaw) Ry(pitch) Rx(roll): the mount's axes in base_link.
        let r = [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ];
        let mut out = self.clone();
        for i in 0..self.t.len() {
            let w = [self.gyro_x[i], self.gyro_y[i], self.yaw_rate[i]];
            let turn = |row: &[f64; 3]| row[0] * w[0] + row[1] * w[1] + row[2] * w[2];
            out.gyro_x[i] = turn(&r[0]);
            out.gyro_y[i] = turn(&r[1]);
            out.yaw_rate[i] = turn(&r[2]);
        }
        out
    }
}

/// A drive read from a CSV.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Drive {
    /// s.
    pub t: Vec<f64>,
    /// rad/s, roll rate.
    pub gyro_x: Vec<f64>,
    /// rad/s, pitch rate.
    pub gyro_y: Vec<f64>,
    /// m/s.
    pub speed: Vec<f64>,
    /// rad/s.
    pub yaw_rate: Vec<f64>,
}

/// Why a CSV can't be read.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum CsvError {
    /// No rows.
    Empty,
    /// The columns it needs aren't there.
    Columns,
    /// A cell isn't a number: its line.
    Number(usize),
}

impl fmt::Display for CsvError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            CsvError::Empty => write!(f, "no samples"),
            CsvError::Columns => write!(
                f,
                "needs columns t, gyro_x, gyro_y, speed, and gyro_z or steer"
            ),
            CsvError::Number(line) => write!(f, "line {line}: not a number"),
        }
    }
}

impl std::error::Error for CsvError {}

/// The drive from a CSV's text: a header, then t, gyro_x, gyro_y, speed, and gyro_z or
/// steer (rad, then the yaw rate is v tan(steer) / `wheelbase`).
///
/// # Errors
///
/// [`CsvError`]: no rows, missing columns, or a cell that isn't a number.
pub fn read_csv(text: &str, wheelbase: f64) -> Result<Drive, CsvError> {
    let mut lines = text.lines().filter(|l| !l.trim().is_empty());
    let header: Vec<&str> = lines
        .next()
        .ok_or(CsvError::Empty)?
        .split(',')
        .map(str::trim)
        .collect();
    let col = |name: &str| header.iter().position(|h| *h == name);
    let (Some(t), Some(gx), Some(gy), Some(v)) =
        (col("t"), col("gyro_x"), col("gyro_y"), col("speed"))
    else {
        return Err(CsvError::Columns);
    };
    let turn = match (col("gyro_z"), col("steer")) {
        (Some(z), _) => (z, false),
        (None, Some(s)) => (s, true),
        (None, None) => return Err(CsvError::Columns),
    };
    let mut drive = Drive::default();
    for (k, line) in lines.enumerate() {
        let cells: Vec<f64> = line
            .split(',')
            .map(|c| c.trim().parse::<f64>())
            .collect::<Result<_, _>>()
            .map_err(|_| CsvError::Number(k + 2))?;
        let get = |i: usize| cells.get(i).copied().ok_or(CsvError::Number(k + 2));
        let speed = get(v)?;
        drive.t.push(get(t)?);
        drive.gyro_x.push(get(gx)?);
        drive.gyro_y.push(get(gy)?);
        drive.speed.push(speed);
        let r = get(turn.0)?;
        drive.yaw_rate.push(if turn.1 {
            speed * r.tan() / wheelbase
        } else {
            r
        });
    }
    if drive.t.is_empty() {
        return Err(CsvError::Empty);
    }
    Ok(drive)
}

/// `vehicle.yaml`'s `body_springs:` lines for what was fitted.
#[must_use]
pub fn yaml_lines(found: &Fit, cg_height: f64) -> Vec<String> {
    let mut out = vec!["body_springs:".to_string()];
    for (name, spring) in [("pitch", found.pitch), ("roll", found.roll)] {
        match spring {
            Some(s) if s.frequency != 0.0 => {
                out.push(format!("  {name}:"));
                out.push(format!(
                    "    frequency: {:.2}   # Hz, fitted on {} steps",
                    s.frequency, s.steps
                ));
                out.push(format!("    damping: {:.2}", s.damping));
                out.push(match s.gyration(cg_height) {
                    Some(r) => format!("    gyration: {r:.2}"),
                    None => "    # gyration: not fitted (no push seen)".to_string(),
                });
            }
            other => {
                let why = other
                    .and_then(|s| s.doubt)
                    .map_or("no step in its push".to_string(), |d| d.to_string());
                out.push(format!("  # {name}: not fitted ({why})"));
            }
        }
    }
    let masts: Vec<Spring> = [found.mast_pitch, found.mast_roll]
        .into_iter()
        .flatten()
        .filter(|s| s.frequency != 0.0)
        .collect();
    // Python's max(): the first of the most steps.
    if let Some(best) = masts.iter().fold(None::<&Spring>, |b, s| match b {
        Some(b) if b.steps >= s.steps => Some(b),
        _ => Some(s),
    }) {
        out.push("  mounts:".into());
        out.push("    imu_link:".into());
        out.push(format!("      frequency: {:.2}", best.frequency));
        out.push(format!("      damping: {:.2}", best.damping));
        out.push(if best.gain > 0.0 {
            format!("      length: {:.2}", 1.0 / best.gain)
        } else {
            "      # length: not fitted".into()
        });
    }
    out
}
