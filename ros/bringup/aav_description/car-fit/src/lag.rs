//! An actuator's lag from a drive: what was asked against what it did, as a first-order
//! lag after a dead time (`vehicle.yaml`'s `steer_lag`, `steer_dead_time`; the throttle's
//! and brake's the same way):
//!
//! ```text
//! y'(t) = (u(t - d) - y(t)) / tau
//! ```
//!
//! A grid search over `d` and `tau` (no solver to tune, and the answer is the grid's best),
//! scored by the RMS of the gap on one even clock. The residual against the signal's own
//! spread says whether the fit explains the data (the design's check 3).

/// s: the even clock the series are put on.
pub const DT: f64 = 0.01;
/// s: the dead times tried, 0 to this, every [`DT`].
pub const MOST_DEAD: f64 = 0.5;
/// s: the lags tried, from [`LEAST_TAU`] to this, each 5 % above the last.
pub const MOST_TAU: f64 = 2.0;
/// s: the shortest lag tried.
pub const LEAST_TAU: f64 = 0.01;

/// The fit.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LagFit {
    /// s.
    pub tau: f64,
    /// s.
    pub dead: f64,
    /// The RMS gap between the model and what the actuator did.
    pub rms: f64,
    /// The RMS of what the actuator did about its mean: `rms / spread` is the residual's share.
    pub spread: f64,
    /// Samples on the even clock.
    pub samples: usize,
}

impl LagFit {
    /// The residual over the signal's spread: 0 explains everything.
    #[must_use]
    pub fn residual(&self) -> f64 {
        if self.spread > 0.0 {
            self.rms / self.spread
        } else {
            f64::INFINITY
        }
    }
}

/// The value of a series (t ascending) at `t`, held from the last sample (a command holds).
fn held(t: &[f64], v: &[f64], at: f64) -> Option<f64> {
    let k = t.partition_point(|x| *x <= at);
    k.checked_sub(1).and_then(|i| v.get(i).copied())
}

/// The value at `t`, between two samples (a measurement).
fn between(t: &[f64], v: &[f64], at: f64) -> Option<f64> {
    let k = t.partition_point(|x| *x <= at);
    let (i, j) = (k.checked_sub(1)?, k);
    let (t0, t1, v0, v1) = (*t.get(i)?, *t.get(j)?, *v.get(i)?, *v.get(j)?);
    if t1 <= t0 {
        return Some(v0);
    }
    Some(v0 + (v1 - v0) * (at - t0) / (t1 - t0))
}

/// The model's answer to `u` (on the even clock) from `y0`.
fn simulate(u: &[f64], y0: f64, tau: f64, dead_steps: usize) -> Vec<f64> {
    // The exact step of a first-order lag held over DT.
    let a = 1.0 - (-DT / tau).exp();
    let mut y = y0;
    u.iter()
        .enumerate()
        .map(|(k, _)| {
            let input = k
                .checked_sub(dead_steps)
                .and_then(|i| u.get(i))
                .or_else(|| u.first())
                .copied()
                .unwrap_or(0.0);
            y += a * (input - y);
            y
        })
        .collect()
}

/// Asked and done on one even clock of [`DT`] over the span they share; `None` under 2 s.
fn even(
    asked_t: &[f64],
    asked: &[f64],
    did_t: &[f64],
    did: &[f64],
) -> Option<(Vec<f64>, Vec<f64>)> {
    let start = asked_t.first()?.max(*did_t.first()?);
    let end = asked_t.last()?.min(*did_t.last()?);
    if end - start < 2.0 {
        return None;
    }
    // The clock's ticks, counted up from the start (no float-to-int cast).
    let clock = (0..)
        .map(|k: u32| start + DT * f64::from(k))
        .take_while(|t| *t < end);
    let (u, y): (Vec<f64>, Vec<f64>) = clock
        .filter_map(|t| Some((held(asked_t, asked, t)?, between(did_t, did, t)?)))
        .unzip();
    (y.len() >= 2).then_some((u, y))
}

fn rms(model: &[f64], y: &[f64]) -> f64 {
    let count = f64::from(u32::try_from(y.len().max(1)).unwrap_or(u32::MAX));
    (model
        .iter()
        .zip(y)
        .map(|(a, b)| (a - b).powi(2))
        .sum::<f64>()
        / count)
        .sqrt()
}

/// s to whole steps of [`DT`].
fn steps_of(dead: f64) -> usize {
    (0..)
        .find(|k: &u32| DT * (f64::from(*k) + 0.5) > dead)
        .and_then(|k| usize::try_from(k).ok())
        .unwrap_or(0)
}

/// The RMS gap between what the actuator did and the model with `tau` and `dead`
/// replaying what was asked (sim against real for one actuator). `None` under 2 s.
#[must_use]
pub fn gap(
    asked_t: &[f64],
    asked: &[f64],
    did_t: &[f64],
    did: &[f64],
    tau: f64,
    dead: f64,
) -> Option<f64> {
    let (u, y) = even(asked_t, asked, did_t, did)?;
    Some(rms(&simulate(&u, y[0], tau.max(1e-3), steps_of(dead)), &y))
}

/// Fit a first-order lag after a dead time: `asked` (t, u), `did` (t, y). `None` when they
/// share under 2 s or what it did never changed.
#[must_use]
pub fn fit(asked_t: &[f64], asked: &[f64], did_t: &[f64], did: &[f64]) -> Option<LagFit> {
    let (u, y) = even(asked_t, asked, did_t, did)?;
    let samples = y.len();
    let count = f64::from(u32::try_from(samples).unwrap_or(u32::MAX));
    let mean = y.iter().sum::<f64>() / count;
    let spread = (y.iter().map(|v| (v - mean).powi(2)).sum::<f64>() / count).sqrt();
    if spread < 1e-9 {
        return None;
    }
    let mut best: Option<LagFit> = None;
    let mut tau = LEAST_TAU;
    while tau <= MOST_TAU {
        let mut dead_steps = 0usize;
        while f64::from(u32::try_from(dead_steps).unwrap_or(u32::MAX)) * DT <= MOST_DEAD + 1e-9 {
            let rms = rms(&simulate(&u, y[0], tau, dead_steps), &y);
            if best.is_none_or(|b| rms < b.rms) {
                best = Some(LagFit {
                    tau,
                    dead: DT * f64::from(u32::try_from(dead_steps).unwrap_or(u32::MAX)),
                    rms,
                    spread,
                    samples,
                });
            }
            dead_steps += 1;
        }
        tau *= 1.05;
    }
    best
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::gauss::Gauss;

    /// A square wave of steering asked, and what a lagged actuator did, every 20 ms.
    fn run(tau: f64, dead: f64, noise: f64) -> (Vec<f64>, Vec<f64>, Vec<f64>, Vec<f64>) {
        let mut g = Gauss::new(7);
        let t: Vec<f64> = (0..1500).map(|k| f64::from(k) * 0.02).collect();
        let u: Vec<f64> = t
            .iter()
            .map(|x| {
                if (x / 3.0).floor() % 2.0 == 0.0 {
                    0.3
                } else {
                    -0.2
                }
            })
            .collect();
        let mut y = 0.3;
        let did: Vec<f64> = t
            .iter()
            .map(|x| {
                // The reading at x, then 1 ms steps to the next sample: the true lag, not
                // the grid's; the input as asked at each millisecond, `dead` s before.
                let reading = y + noise * g.normal();
                for k in 0..20 {
                    let input = held(&t, &u, x + f64::from(k) * 0.001 - dead).unwrap_or(0.3);
                    y += (1.0 - (-0.001 / tau).exp()) * (input - y);
                }
                reading
            })
            .collect();
        (t.clone(), u, t, did)
    }

    #[test]
    fn a_hidden_lag_and_dead_time_are_found() {
        for (tau, dead) in [(0.1, 0.0), (0.25, 0.08), (0.6, 0.2)] {
            let (at, u, dt, y) = run(tau, dead, 0.0);
            let f = fit(&at, &u, &dt, &y).expect("fit");
            assert!((f.tau - tau).abs() / tau < 0.08, "tau {} for {tau}", f.tau);
            assert!((f.dead - dead).abs() <= 0.02, "dead {} for {dead}", f.dead);
            assert!(f.residual() < 0.05, "{}", f.residual());
        }
    }

    #[test]
    fn noise_raises_the_residual_not_the_answer() {
        let (at, u, dt, y) = run(0.25, 0.05, 0.02);
        let f = fit(&at, &u, &dt, &y).expect("fit");
        assert!((f.tau - 0.25).abs() / 0.25 < 0.15, "{}", f.tau);
        assert!(f.residual() > 0.05);
    }

    #[test]
    fn nothing_to_fit_says_so() {
        let t: Vec<f64> = (0..50).map(|k| f64::from(k) * 0.02).collect();
        let flat = vec![0.1; 50];
        assert!(fit(&t, &flat, &t, &flat).is_none(), "1 s is too short");
        let t: Vec<f64> = (0..500).map(|k| f64::from(k) * 0.02).collect();
        let flat = vec![0.1; 500];
        assert!(fit(&t, &flat, &t, &flat).is_none(), "never changed");
        assert!(fit(&[], &[], &[], &[]).is_none());
    }
}
