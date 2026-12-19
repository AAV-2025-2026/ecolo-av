//! The data's checks (Places as the home, step 5b: [the checks](../../../../docs/designs/2026-12-18_places-home.md#the-checks)):
//! a set of numbers is taken only when every check passes; else the report says which
//! failed and the old numbers stay. No person's view: the data decides.
//!
//! | # | Check | Pass |
//! |---|---|---|
//! | 1 | repeats | [`RUNS`] runs of the test |
//! | 2 | they agree | each number's spread (max − min) under [`AGREE`] of its mean, each run fitted alone |
//! | 3 | the fit explains the data | the residual under [`RESIDUAL`] of the signal's spread, each run |
//! | 4 | closer than the old, held out | fitted on all runs but the last; the last replayed through the model: the gap with the new numbers smaller than with the old |
//! | 5 | the stop check | a number that lengthens the stop (a brake's lag or dead time) may not grow: the stopping law's margin kept. Steering's and the throttle's don't change a stop |
//!
//! Today's job: an actuator's lag and dead time (`lag`). The springs and the IMU's noise
//! join with their own replay.

use crate::lag::{self, LagFit};

/// Runs needed.
pub const RUNS: usize = 3;
/// Each number's spread over its mean, at most.
pub const AGREE: f64 = 0.15;
/// The residual over the signal's spread, at most.
pub const RESIDUAL: f64 = 0.30;
/// s: a dead time's spread at most this is agreement however small its mean.
pub const DEAD_SLACK: f64 = 0.02;

/// Which actuator.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Actuator {
    /// The steering.
    Steer,
    /// The throttle.
    Throttle,
    /// The brake: its numbers lengthen a stop.
    Brake,
}

impl Actuator {
    /// Its name in `vehicle.yaml` (`steer_lag`, `steer_dead_time`).
    #[must_use]
    pub fn name(self) -> &'static str {
        match self {
            Self::Steer => "steer",
            Self::Throttle => "throttle",
            Self::Brake => "brake",
        }
    }

    /// From its name.
    #[must_use]
    pub fn parse(s: &str) -> Option<Self> {
        [Self::Steer, Self::Throttle, Self::Brake]
            .into_iter()
            .find(|a| a.name() == s)
    }
}

/// One run: what was asked and what the actuator did (stamps, values).
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Run {
    /// Asked: stamps.
    pub asked_t: Vec<f64>,
    /// Asked: values.
    pub asked: Vec<f64>,
    /// Done: stamps.
    pub did_t: Vec<f64>,
    /// Done: values.
    pub did: Vec<f64>,
}

/// One check's answer.
#[derive(Debug, Clone, PartialEq)]
pub struct Check {
    /// Its number in the table above.
    pub number: u8,
    /// Its name.
    pub name: &'static str,
    /// Passed.
    pub pass: bool,
    /// What was found, in words.
    pub found: String,
}

/// The checks' report.
#[derive(Debug, Clone, PartialEq)]
pub struct Report {
    /// The actuator.
    pub actuator: Actuator,
    /// Each run's fit (`None`: nothing to fit in it).
    pub fits: Vec<Option<LagFit>>,
    /// The numbers fitted on all runs but the held-out one: (lag, dead time).
    pub new: Option<(f64, f64)>,
    /// The old numbers.
    pub old: (f64, f64),
    /// Every check.
    pub checks: Vec<Check>,
}

impl Report {
    /// Every check passed: the numbers may be taken.
    #[must_use]
    pub fn take(&self) -> bool {
        self.new.is_some() && self.checks.iter().all(|c| c.pass)
    }
}

fn mean(v: &[f64]) -> f64 {
    v.iter().sum::<f64>() / f64::from(u32::try_from(v.len().max(1)).unwrap_or(u32::MAX))
}

/// Several runs fitted as one: each run's fit, its numbers weighed by its samples.
fn joint(fits: &[LagFit]) -> Option<(f64, f64)> {
    let total: f64 = fits
        .iter()
        .map(|f| f64::from(u32::try_from(f.samples).unwrap_or(u32::MAX)))
        .sum();
    (total > 0.0).then(|| {
        let w = |f: &LagFit| f64::from(u32::try_from(f.samples).unwrap_or(u32::MAX)) / total;
        (
            fits.iter().map(|f| f.tau * w(f)).sum(),
            fits.iter().map(|f| f.dead * w(f)).sum(),
        )
    })
}

/// The checks on `runs` for `actuator`, against the `old` (lag, dead time).
#[must_use]
pub fn check(actuator: Actuator, runs: &[Run], old: (f64, f64)) -> Report {
    let fits: Vec<Option<LagFit>> = runs
        .iter()
        .map(|r| lag::fit(&r.asked_t, &r.asked, &r.did_t, &r.did))
        .collect();
    let good: Vec<LagFit> = fits.iter().flatten().copied().collect();
    let mut checks = Vec::new();
    checks.push(Check {
        number: 1,
        name: "repeats",
        pass: good.len() >= RUNS,
        found: format!(
            "{} runs fitted of {} ({RUNS} needed)",
            good.len(),
            runs.len()
        ),
    });
    let spread = |v: &[f64]| {
        let (lo, hi) = v
            .iter()
            .fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), x| {
                (a.min(*x), b.max(*x))
            });
        hi - lo
    };
    let taus: Vec<f64> = good.iter().map(|f| f.tau).collect();
    let deads: Vec<f64> = good.iter().map(|f| f.dead).collect();
    let tau_share = if taus.is_empty() {
        f64::INFINITY
    } else {
        spread(&taus) / mean(&taus)
    };
    let dead_spread = if deads.is_empty() {
        f64::INFINITY
    } else {
        spread(&deads)
    };
    let dead_ok = dead_spread <= DEAD_SLACK.max(AGREE * mean(&deads));
    checks.push(Check {
        number: 2,
        name: "they agree",
        pass: tau_share <= AGREE && dead_ok,
        found: format!(
            "lag {} (spread {:.0} %), dead time {} (spread {:.3} s)",
            taus.iter()
                .map(|t| format!("{t:.3}"))
                .collect::<Vec<_>>()
                .join(" "),
            100.0 * tau_share,
            deads
                .iter()
                .map(|t| format!("{t:.3}"))
                .collect::<Vec<_>>()
                .join(" "),
            dead_spread
        ),
    });
    let worst = good.iter().map(LagFit::residual).fold(0.0, f64::max);
    checks.push(Check {
        number: 3,
        name: "the fit explains the data",
        pass: !good.is_empty() && worst <= RESIDUAL,
        found: format!("worst residual {:.0} % of the spread", 100.0 * worst),
    });
    // 4: fitted on all but the last run; the last replayed with old and new.
    let (held, fitted) = match (fits.split_last(), good.len() >= 2) {
        (Some((Some(_), rest)), true) => (
            runs.last(),
            rest.iter().flatten().copied().collect::<Vec<_>>(),
        ),
        _ => (None, Vec::new()),
    };
    let new = joint(&fitted);
    let closer = match (held, new) {
        (Some(r), Some(n)) => {
            let gap = |p: (f64, f64)| lag::gap(&r.asked_t, &r.asked, &r.did_t, &r.did, p.0, p.1);
            match (gap(n), gap(old)) {
                (Some(g_new), Some(g_old)) => Some((g_new, g_old)),
                _ => None,
            }
        }
        _ => None,
    };
    checks.push(Check {
        number: 4,
        name: "closer than the old, held out",
        pass: closer.is_some_and(|(n, o)| n < o),
        found: closer.map_or_else(
            || "no held-out run to replay".to_owned(),
            |(n, o)| format!("the last run's gap: new {n:.4}, old {o:.4} (RMS)"),
        ),
    });
    let longer = actuator == Actuator::Brake
        && new.is_some_and(|(tau, dead)| tau > old.0 + 1e-9 || dead > old.1 + 1e-9);
    checks.push(Check {
        number: 5,
        name: "the stop check",
        pass: !longer,
        found: if actuator == Actuator::Brake {
            if longer {
                "the brake would be slower than the stopping law assumes: not taken".into()
            } else {
                "the brake no slower than assumed".into()
            }
        } else {
            format!("the {} doesn't lengthen a stop", actuator.name())
        },
    });
    Report {
        actuator,
        fits,
        new,
        old,
        checks,
    }
}

/// The report in words, a line a check, and the numbers to take (or not).
#[must_use]
pub fn words(r: &Report) -> Vec<String> {
    let mut out = vec![format!(
        "# {}: old lag {:.3} s, dead time {:.3} s",
        r.actuator.name(),
        r.old.0,
        r.old.1
    )];
    for c in &r.checks {
        out.push(format!(
            "# {} {} {}: {}",
            if c.pass { "PASS" } else { "FAIL" },
            c.number,
            c.name,
            c.found
        ));
    }
    match (r.take(), r.new) {
        (true, Some((tau, dead))) => {
            out.push(format!("{}_lag: {tau:.3}", r.actuator.name()));
            out.push(format!("{}_dead_time: {dead:.3}", r.actuator.name()));
        }
        _ => out.push("# NOT TAKEN: the old numbers stay".into()),
    }
    out
}

/// `vehicle.yaml`'s text with `key` under `actuators:` set to `value`, its comment saying
/// where the number came from (`tag`); a commented-out key (`# steer_dead_time: 0.0`) is
/// put back in. `None` when there is no such key.
#[must_use]
pub fn set_actuator(text: &str, key: &str, value: f64, tag: &str) -> Option<String> {
    let mut in_block = false;
    let mut done = false;
    let mut out = Vec::new();
    for line in text.lines() {
        let trimmed = line.trim_start();
        if !line.starts_with(' ') && !line.is_empty() && !line.starts_with('#') {
            in_block = line.starts_with("actuators:");
        }
        let bare = trimmed.trim_start_matches('#').trim_start();
        if in_block && !done && bare.starts_with(&format!("{key}:")) {
            out.push(format!("  {key}: {value:.3}   # s. MEASURED {tag}"));
            done = true;
        } else {
            out.push(line.to_owned());
        }
    }
    done.then(|| {
        let mut t = out.join("\n");
        if text.ends_with('\n') {
            t.push('\n');
        }
        t
    })
}

/// Today's actuator numbers from `vehicle.yaml`'s text: (lag, dead time); a dead time not
/// set is 0 (the model's).
#[must_use]
pub fn old_numbers(text: &str, actuator: Actuator) -> Option<(f64, f64)> {
    let mut in_block = false;
    let (mut lag, mut dead) = (None, 0.0);
    for line in text.lines() {
        if !line.starts_with(' ') && !line.is_empty() && !line.starts_with('#') {
            in_block = line.starts_with("actuators:");
        }
        let t = line.trim_start();
        let value = |t: &str| -> Option<f64> {
            t.split_once(':')?.1.split('#').next()?.trim().parse().ok()
        };
        if in_block && t.starts_with(&format!("{}_lag:", actuator.name())) {
            lag = value(t);
        }
        if in_block && t.starts_with(&format!("{}_dead_time:", actuator.name())) {
            dead = value(t).unwrap_or(0.0);
        }
    }
    lag.map(|l| (l, dead))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::gauss::Gauss;

    /// Steering steps through a lag `tau` after `dead`, every 20 ms, with noise.
    fn run(tau: f64, dead: f64, seed: u64, noise: f64) -> Run {
        let mut g = Gauss::new(seed);
        let t: Vec<f64> = (0..1000).map(|k| f64::from(k) * 0.02).collect();
        let u: Vec<f64> = t
            .iter()
            .map(|x| [0.0, 0.25, -0.15, 0.1][((x / 2.5).floor() as usize) % 4])
            .collect();
        let at = |x: f64| u[t.partition_point(|v| *v <= x).saturating_sub(1)];
        let mut y = 0.0;
        let did = t
            .iter()
            .map(|x| {
                let reading = y + noise * g.normal();
                for k in 0..20 {
                    let input = if x + f64::from(k) * 0.001 - dead < 0.0 {
                        0.0
                    } else {
                        at(x + f64::from(k) * 0.001 - dead)
                    };
                    y += (1.0 - (-0.001 / tau).exp()) * (input - y);
                }
                reading
            })
            .collect();
        Run {
            asked_t: t.clone(),
            asked: u,
            did_t: t,
            did,
        }
    }

    #[test]
    fn a_hidden_car_is_found_and_taken() {
        let runs: Vec<Run> = (0..3).map(|k| run(0.3, 0.06, 10 + k, 0.002)).collect();
        let r = check(Actuator::Steer, &runs, (0.1, 0.0));
        assert!(r.take(), "{:#?}", words(&r));
        let (tau, dead) = r.new.expect("new");
        assert!((tau - 0.3).abs() < 0.03, "{tau}");
        assert!((dead - 0.06).abs() <= 0.02, "{dead}");
    }

    #[test]
    fn runs_that_disagree_are_not_taken() {
        // A bump read as a lag: one run's actuator twice as slow.
        let runs = vec![
            run(0.3, 0.06, 1, 0.002),
            run(0.3, 0.06, 2, 0.002),
            run(0.6, 0.06, 3, 0.002),
        ];
        let r = check(Actuator::Steer, &runs, (0.1, 0.0));
        assert!(!r.take());
        assert!(!r.checks[1].pass, "{:?}", r.checks[1]);
        assert!(words(&r).last().is_some_and(|l| l.contains("NOT TAKEN")));
    }

    #[test]
    fn two_runs_are_too_few() {
        let runs: Vec<Run> = (0..2).map(|k| run(0.3, 0.06, k, 0.002)).collect();
        assert!(!check(Actuator::Steer, &runs, (0.1, 0.0)).take());
    }

    #[test]
    fn the_old_numbers_already_right_are_not_beaten() {
        let runs: Vec<Run> = (0..3).map(|k| run(0.3, 0.06, 20 + k, 0.002)).collect();
        let r = check(Actuator::Steer, &runs, (0.3, 0.06));
        // The new fit can't be much closer than the truth: check 4 may go either way, but a
        // noisy run never makes a wild number.
        let (tau, _) = r.new.expect("new");
        assert!((tau - 0.3).abs() < 0.03);
    }

    #[test]
    fn vehicle_yaml_reads_and_takes_the_numbers() {
        let text = include_str!("../../config/vehicle.yaml");
        let (lag, dead) = old_numbers(text, Actuator::Steer).expect("old");
        assert_eq!((lag, dead), (0.1, 0.0));
        let new =
            set_actuator(text, "steer_lag", 0.3, "19 Dec 2026 (car-fit, RUN ALL)").expect("lag");
        let new = set_actuator(
            &new,
            "steer_dead_time",
            0.06,
            "19 Dec 2026 (car-fit, RUN ALL)",
        )
        .expect("dead");
        assert_eq!(old_numbers(&new, Actuator::Steer), Some((0.3, 0.06)));
        // Only those two lines changed.
        let changed = text
            .lines()
            .zip(new.lines())
            .filter(|(a, b)| a != b)
            .count();
        assert_eq!(changed, 2);
        assert_eq!(text.lines().count(), new.lines().count());
        assert!(set_actuator(text, "no_such_key", 1.0, "x").is_none());
    }

    #[test]
    fn a_slower_brake_fails_the_stop_check() {
        let runs: Vec<Run> = (0..3).map(|k| run(0.4, 0.06, 30 + k, 0.002)).collect();
        let r = check(Actuator::Brake, &runs, (0.2, 0.0));
        assert!(!r.checks[4].pass);
        assert!(!r.take());
        // A quicker brake than assumed passes it.
        let r = check(Actuator::Brake, &runs, (0.6, 0.1));
        assert!(r.checks[4].pass);
    }
}
