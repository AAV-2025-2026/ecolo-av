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
//! | 5 | the stop check | a number that shortens the planned stop (a brake's lag or dead time) may not shrink: a brake quicker than the stopping law assumes is **capped** at the law's number (the deceleration the locks plan around; review H1), the measured one kept beside it (what the brakes did); a slower brake is taken (more careful). Steering's, the throttle's and the springs don't change a stop |
//!
//! The jobs: an actuator's lag and dead time ([`check`], `lag`); the body's springs, pitch
//! or roll, with their delay ([`check_springs`], `springs`).

use crate::lag::{self, LagFit};
use crate::springs::{self, Axis, Drive, Motion, Params};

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
    /// The numbers to take: (lag, dead time). The measured ones, or for a brake quicker
    /// than the stopping law assumes, the law's (the cap; check 5).
    pub new: Option<(f64, f64)>,
    /// The numbers fitted on all runs but the held-out one: (lag, dead time), what the
    /// actuator did. Always kept and shown, capped or not.
    pub measured: Option<(f64, f64)>,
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

    /// The brake was quicker than the stopping law assumes: taken at the law's numbers.
    #[must_use]
    pub fn capped(&self) -> bool {
        self.new.is_some() && self.new != self.measured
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
    let measured = joint(&fitted);
    let closer = match (held, measured) {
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
    // The stopping law plans with these numbers: a brake quicker than it assumes would
    // shorten every planned stop, its margin spent by the data alone (review H1). So the
    // law's number is the cap (Ben, 19 Dec: "set that to the max. It still gives us what
    // that force is"): taken at most as quick as assumed, the measured kept beside it. A
    // slower one only makes the plans more careful, and is the car as it is.
    let new = measured.map(|m| stop_capped(actuator, m, old));
    let capped = new != measured;
    checks.push(Check {
        number: 5,
        name: "the stop check",
        pass: true,
        found: match (actuator, measured) {
            (Actuator::Brake, Some((tau, dead))) if capped => format!(
                "the brake measured quicker (lag {tau:.3} s, dead time {dead:.3} s) than the \
                 stopping law assumes ({:.3}, {:.3}): capped at the law's, the stops planned \
                 no shorter; the measured kept",
                old.0, old.1
            ),
            (Actuator::Brake, _) => {
                "the brake no quicker than assumed: the stops planned no shorter".into()
            }
            _ => format!("the {} doesn't lengthen a stop", actuator.name()),
        },
    });
    Report {
        actuator,
        fits,
        new,
        measured,
        old,
        checks,
    }
}

/// The numbers to take from the `measured` (lag, dead time): a brake's each no quicker
/// than the stopping law's `old` (the cap); every other actuator's as measured.
#[must_use]
pub fn stop_capped(actuator: Actuator, measured: (f64, f64), old: (f64, f64)) -> (f64, f64) {
    if actuator == Actuator::Brake {
        (measured.0.max(old.0), measured.1.max(old.1))
    } else {
        measured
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
            if r.capped() {
                out.push(
                    "# CAPPED at the stopping law's numbers: what the locks plan around; \
                     the brakes did the measured"
                        .into(),
                );
            }
        }
        _ => out.push("# NOT TAKEN: the old numbers stay".into()),
    }
    // What the actuator did, always, capped or not taken.
    if let Some((tau, dead)) = r.measured {
        out.push(format!("{}_lag_measured: {tau:.3}", r.actuator.name()));
        out.push(format!(
            "{}_dead_time_measured: {dead:.3}",
            r.actuator.name()
        ));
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

/// A number in `vehicle.yaml`'s text at `path` (`["body_springs", "pitch", "frequency"]`):
/// block YAML read by its indents, `key: number # comment`.
#[must_use]
pub fn yaml_number(text: &str, path: &[&str]) -> Option<f64> {
    let mut stack: Vec<(usize, &str)> = Vec::new();
    for line in text.lines() {
        let trimmed = line.trim_start();
        if trimmed.is_empty() || trimmed.starts_with('#') {
            continue;
        }
        let indent = line.len() - trimmed.len();
        let Some((key, rest)) = trimmed.split_once(':') else {
            continue;
        };
        while stack.last().is_some_and(|(i, _)| *i >= indent) {
            stack.pop();
        }
        stack.push((indent, key.trim()));
        if stack.len() == path.len() && stack.iter().zip(path).all(|((_, k), p)| k == p) {
            return rest.split('#').next()?.trim().parse().ok();
        }
    }
    None
}

/// `text` with the number at `path` set to `value`, its comment `note`; `None` when the
/// key is not there.
#[must_use]
pub fn set_yaml_number(text: &str, path: &[&str], value: f64, note: &str) -> Option<String> {
    let mut stack: Vec<(usize, String)> = Vec::new();
    let mut done = false;
    let mut out = Vec::new();
    for line in text.lines() {
        let trimmed = line.trim_start();
        let indent = line.len() - trimmed.len();
        let key = (!trimmed.is_empty() && !trimmed.starts_with('#'))
            .then(|| trimmed.split_once(':').map(|(k, _)| k.trim().to_owned()))
            .flatten();
        if let Some(key) = key {
            while stack.last().is_some_and(|(i, _)| *i >= indent) {
                stack.pop();
            }
            stack.push((indent, key));
            if !done
                && stack.len() == path.len()
                && stack.iter().zip(path).all(|((_, k), p)| k == p)
            {
                out.push(format!(
                    "{}{}: {value:.3}   # {note}",
                    " ".repeat(indent),
                    path[path.len() - 1]
                ));
                done = true;
                continue;
            }
        }
        out.push(line.to_owned());
    }
    done.then(|| {
        let mut t = out.join("\n");
        if text.ends_with('\n') {
            t.push('\n');
        }
        t
    })
}

/// The springs `vehicle.yaml` holds for `axis`: the model's parameters (the IMU's mast,
/// `mounts: imu_link`, as its mast) and the delay the IMU sees, the body's `delay` plus the
/// IMU's own `imu_lag` (what a fit finds: the two add). `None` without the body's spring or
/// the centre of mass's height.
#[must_use]
pub fn old_springs(text: &str, axis: Axis) -> Option<(Params, f64)> {
    let a = axis.name();
    let get = |path: &[&str]| yaml_number(text, path);
    let h = get(&["vehicle", "centre_of_mass", "height"])?;
    let r = get(&["body_springs", a, "gyration"])?;
    let length = get(&["body_springs", "mounts", "imu_link", "length"]).unwrap_or(0.0);
    Some((
        [
            get(&["body_springs", a, "frequency"])?,
            get(&["body_springs", a, "damping"])?,
            if r > 0.0 { h / (r * r) } else { 0.0 },
            get(&["body_springs", "mounts", "imu_link", "frequency"]).unwrap_or(0.0),
            get(&["body_springs", "mounts", "imu_link", "damping"]).unwrap_or(0.0),
            if length > 0.0 { 1.0 / length } else { 0.0 },
        ],
        get(&["body_springs", a, "delay"]).unwrap_or(0.0) + imu_lag(text),
    ))
}

/// rad: `vehicle.yaml`'s `sensors: imu_link: rpy: [roll, pitch, yaw]`, the IMU's mount;
/// zeros when not there.
#[must_use]
pub fn imu_mount(text: &str) -> [f64; 3] {
    let mut stack: Vec<(usize, &str)> = Vec::new();
    for line in text.lines() {
        let trimmed = line.trim_start();
        if trimmed.is_empty() || trimmed.starts_with('#') {
            continue;
        }
        let indent = line.len() - trimmed.len();
        let Some((key, rest)) = trimmed.split_once(':') else {
            continue;
        };
        while stack.last().is_some_and(|(i, _)| *i >= indent) {
            stack.pop();
        }
        stack.push((indent, key.trim()));
        let keys: Vec<&str> = stack.iter().map(|(_, k)| *k).collect();
        if keys == ["sensors", "imu_link", "rpy"] {
            let inside = rest
                .split('#')
                .next()
                .unwrap_or_default()
                .trim()
                .trim_start_matches('[')
                .trim_end_matches(']');
            let v: Vec<f64> = inside
                .split(',')
                .filter_map(|x| x.trim().parse().ok())
                .collect();
            if let [r, p, y] = v[..] {
                return [r, p, y];
            }
        }
    }
    [0.0; 3]
}

/// s: `vehicle.yaml`'s `body_springs: imu_lag`, 0 when not set.
#[must_use]
pub fn imu_lag(text: &str) -> f64 {
    yaml_number(text, &["body_springs", "imu_lag"]).unwrap_or(0.0)
}

/// The springs' checks' report for one axis.
#[derive(Debug, Clone, PartialEq)]
pub struct SpringReport {
    /// Pitch or roll.
    pub axis: Axis,
    /// Each run's fit (`None`: no step in its push).
    pub fits: Vec<Option<Motion>>,
    /// Fitted on all runs but the held-out one: the parameters and the delay.
    pub new: Option<(Params, f64)>,
    /// The old ones.
    pub old: (Params, f64),
    /// Every check.
    pub checks: Vec<Check>,
}

impl SpringReport {
    /// Every check passed: the numbers may be taken.
    #[must_use]
    pub fn take(&self) -> bool {
        self.new.is_some() && self.checks.iter().all(|c| c.pass)
    }
}

/// Several runs' motions as one: each number weighed by its run's steps; the mast's only
/// over the runs that saw one.
fn joint_motion(fits: &[Motion]) -> Option<(Params, f64)> {
    let w = |m: &Motion| f64::from(u32::try_from(m.body.steps).unwrap_or(u32::MAX));
    let total: f64 = fits.iter().map(w).sum();
    if total <= 0.0 {
        return None;
    }
    let mut p = [0.0; 6];
    for m in fits {
        for (k, v) in m.params().iter().enumerate().take(3) {
            p[k] += v * w(m) / total;
        }
    }
    let masts: Vec<&Motion> = fits.iter().filter(|m| m.mast.frequency > 0.0).collect();
    let mast_total: f64 = masts.iter().map(|m| w(m)).sum();
    if mast_total > 0.0 {
        for m in masts {
            for (k, v) in m.params().iter().enumerate().skip(3) {
                p[k] += v * w(m) / mast_total;
            }
        }
    }
    let delay = fits.iter().map(|m| m.delay * w(m)).sum::<f64>() / total;
    Some((p, delay))
}

fn spread_share(v: &[f64]) -> f64 {
    if v.is_empty() {
        return f64::INFINITY;
    }
    let (lo, hi) = v
        .iter()
        .fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), x| {
            (a.min(*x), b.max(*x))
        });
    (hi - lo) / mean(v).abs().max(1e-12)
}

/// The five checks on `drives` (each run's drive) for the body's `axis`, against the `old`
/// parameters and delay ([`old_springs`]).
#[must_use]
pub fn check_springs(axis: Axis, drives: &[Drive], old: (Params, f64)) -> SpringReport {
    let fits: Vec<Option<Motion>> = drives
        .iter()
        .map(|d| springs::fit_motion(d, axis, [old.0[3], old.0[4], old.0[5]]))
        .collect();
    let good: Vec<Motion> = fits.iter().flatten().copied().collect();
    let mut checks = vec![Check {
        number: 1,
        name: "repeats",
        pass: good.len() >= RUNS,
        found: format!(
            "{} runs fitted of {} ({RUNS} needed)",
            good.len(),
            drives.len()
        ),
    }];
    let list = |f: &dyn Fn(&Motion) -> f64, digits: usize| {
        good.iter()
            .map(|m| format!("{:.*}", digits, f(m)))
            .collect::<Vec<_>>()
            .join(" ")
    };
    let shares = [
        spread_share(&good.iter().map(|m| m.body.frequency).collect::<Vec<_>>()),
        spread_share(&good.iter().map(|m| m.body.damping).collect::<Vec<_>>()),
        spread_share(&good.iter().map(|m| m.body.gain).collect::<Vec<_>>()),
    ];
    let delays: Vec<f64> = good.iter().map(|m| m.delay).collect();
    let delay_spread = if delays.is_empty() {
        f64::INFINITY
    } else {
        spread_share(&delays) * mean(&delays)
    };
    let delay_ok = delay_spread <= DEAD_SLACK.max(AGREE * mean(&delays));
    checks.push(Check {
        number: 2,
        name: "they agree",
        pass: shares.iter().all(|s| *s <= AGREE) && delay_ok,
        found: format!(
            "Hz {} ({:.0} %), damping {} ({:.0} %), h/r² {} ({:.0} %), delay {} (spread {:.3} s)",
            list(&|m| m.body.frequency, 2),
            100.0 * shares[0],
            list(&|m| m.body.damping, 2),
            100.0 * shares[1],
            list(&|m| m.body.gain, 2),
            100.0 * shares[2],
            list(&|m| m.delay, 3),
            delay_spread
        ),
    });
    let worst = good.iter().map(Motion::residual).fold(0.0, f64::max);
    checks.push(Check {
        number: 3,
        name: "the fit explains the data",
        pass: !good.is_empty() && worst <= RESIDUAL,
        found: format!("worst residual {:.0} % of the rate's RMS", 100.0 * worst),
    });
    let (held, fitted) = match (fits.split_last(), good.len() >= 2) {
        (Some((Some(_), rest)), true) => (
            drives.last(),
            rest.iter().flatten().copied().collect::<Vec<_>>(),
        ),
        _ => (None, Vec::new()),
    };
    let new = joint_motion(&fitted);
    let closer = match (held, new) {
        (Some(d), Some((p, delay))) => {
            let (rate, push) = axis.signals(d);
            match (
                springs::gap(&d.t, &rate, &push, axis, &p, delay),
                springs::gap(&d.t, &rate, &push, axis, &old.0, old.1),
            ) {
                (Some(n), Some(o)) => Some((n, o)),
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
            |(n, o)| format!("the last run's gap: new {n:.4}, old {o:.4} rad/s (RMS)"),
        ),
    });
    checks.push(Check {
        number: 5,
        name: "the stop check",
        pass: true,
        found: format!("the body's {} doesn't change a stop", axis.name()),
    });
    SpringReport {
        axis,
        fits,
        new,
        old,
        checks,
    }
}

/// The springs' report in words, and the lines to take (or not). `cg_height` turns the
/// gain into the radius of gyration.
#[must_use]
pub fn spring_words(r: &SpringReport, cg_height: f64, imu_lag: f64) -> Vec<String> {
    let a = r.axis.name();
    let gyration = |gain: f64| {
        if gain > 0.0 {
            (cg_height / gain).sqrt()
        } else {
            f64::NAN
        }
    };
    let (op, od) = r.old;
    let mut out = vec![format!(
        "# {a}: old {:.2} Hz, damping {:.2}, gyration {:.2} m, delay {:.3} s (the IMU's lag {imu_lag:.3} s on top)",
        op[0],
        op[1],
        gyration(op[2]),
        od - imu_lag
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
    if op[3] > 0.0 {
        out.push(format!(
            "# the IMU's mast held at the file's {:.2} Hz, damping {:.2}, length {:.2} m (too fast to fit after the averages)",
            op[3],
            op[4],
            if op[5] > 0.0 { 1.0 / op[5] } else { f64::NAN }
        ));
    }
    match (r.take(), r.new) {
        (true, Some((p, delay))) => {
            out.push(format!("{a}_frequency: {:.3}", p[0]));
            out.push(format!("{a}_damping: {:.3}", p[1]));
            out.push(format!("{a}_gyration: {:.3}", gyration(p[2])));
            out.push(format!("{a}_delay: {:.3}", (delay - imu_lag).max(0.0)));
        }
        _ => out.push("# NOT TAKEN: the old numbers stay".into()),
    }
    out
}

/// `vehicle.yaml`'s text with the fitted `axis` written into `body_springs:` (frequency,
/// damping, gyration, and the body's delay: the `delay` the IMU saw less the file's
/// `imu_lag`), each line tagged; `None` when a key is missing.
#[must_use]
pub fn set_springs(
    text: &str,
    axis: Axis,
    p: &Params,
    delay: f64,
    cg_height: f64,
    tag: &str,
) -> Option<String> {
    let a = axis.name();
    let delay = (delay - imu_lag(text)).max(0.0);
    let gyration = (p[2] > 0.0).then(|| (cg_height / p[2]).sqrt())?;
    [
        ("frequency", p[0], "Hz"),
        ("damping", p[1], "ratio"),
        ("gyration", gyration, "m"),
        ("delay", delay, "s"),
    ]
    .iter()
    .try_fold(text.to_owned(), |t, (key, value, unit)| {
        set_yaml_number(
            &t,
            &["body_springs", a, key],
            *value,
            &format!("{unit}. MEASURED {tag}"),
        )
    })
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
        assert!(words(&r).iter().any(|l| l.contains("NOT TAKEN")));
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
    fn a_quicker_brake_is_capped_at_the_stopping_law() {
        // Assumed 0.6 s and 0.1 s, found 0.4 and 0.06: taken at the law's, the stops planned
        // no shorter; the measured kept and shown.
        let runs: Vec<Run> = (0..3).map(|k| run(0.4, 0.06, 30 + k, 0.002)).collect();
        let r = check(Actuator::Brake, &runs, (0.6, 0.1));
        assert!(r.checks[4].pass, "{:#?}", words(&r));
        assert!(r.take() && r.capped(), "{:#?}", words(&r));
        assert_eq!(r.new, Some((0.6, 0.1)));
        let (tau, dead) = r.measured.expect("measured");
        assert!((tau - 0.4).abs() < 0.03 && (dead - 0.06).abs() < 0.03);
        let w = words(&r);
        assert!(w.contains(&"brake_lag: 0.600".to_owned()), "{w:#?}");
        assert!(
            w.iter().any(|l| l.starts_with("brake_lag_measured: 0.4")),
            "{w:#?}"
        );
        assert!(w.iter().any(|l| l.starts_with("# CAPPED")), "{w:#?}");
        // Only the quicker number is capped: a slower lag with a quicker dead time.
        assert_eq!(
            stop_capped(Actuator::Brake, (0.7, 0.02), (0.6, 0.1)),
            (0.7, 0.1)
        );
        // A slower brake than assumed is taken as measured: the plans only more careful.
        let r = check(Actuator::Brake, &runs, (0.2, 0.0));
        assert!(r.take() && !r.capped(), "{:#?}", words(&r));
        assert_eq!(r.new, r.measured);
        // The steering is never capped: it doesn't change a stop.
        assert_eq!(
            stop_capped(Actuator::Steer, (0.1, 0.0), (0.6, 0.1)),
            (0.1, 0.0)
        );
    }

    /// `test_fit_springs.py`'s drive, its IMU's rates made by the model itself with `p`
    /// and `delay` for both axes, plus noise.
    fn sprung(p: &Params, delay: f64, seed: u64) -> Drive {
        let [t, _, _, speed, yaw_rate] = crate::signals::drive(40.0, 0.0, false, seed);
        // 3 s standing first, as a recording starts (REC, then drive).
        let dt = t[1] - t[0];
        let still = (3.0 / dt).round() as usize;
        let t: Vec<f64> = (0..t.len() + still).map(|k| k as f64 * dt).collect();
        let speed: Vec<f64> = std::iter::repeat_n(0.0, still).chain(speed).collect();
        let yaw_rate: Vec<f64> = std::iter::repeat_n(0.0, still).chain(yaw_rate).collect();
        let mut g = Gauss::new(seed + 100);
        let mut d = Drive {
            t,
            gyro_x: Vec::new(),
            gyro_y: Vec::new(),
            speed,
            yaw_rate,
        };
        for axis in [Axis::Pitch, Axis::Roll] {
            // The push itself, not averaged: the fit averages the rate as it does the push.
            let push: Vec<f64> = match axis {
                Axis::Pitch => springs::derivative(&d.t, &d.speed),
                Axis::Roll => d
                    .speed
                    .iter()
                    .zip(&d.yaw_rate)
                    .map(|(v, r)| v * r)
                    .collect(),
            };
            let rate: Vec<f64> = springs::response_delayed(&d.t, &push, axis.sign(), p, delay)
                .into_iter()
                .map(|v| v + 0.002 * g.normal())
                .collect();
            match axis {
                Axis::Pitch => d.gyro_y = rate,
                Axis::Roll => d.gyro_x = rate,
            }
        }
        d
    }

    #[test]
    fn hidden_springs_and_their_delay_are_found_and_taken() {
        let text = include_str!("../../config/vehicle.yaml");
        let old = old_springs(text, Axis::Pitch).expect("old");
        let h = yaml_number(text, &["vehicle", "centre_of_mass", "height"]).expect("h");
        // The hidden body: 1.4 Hz, 0.5, r 0.7 m (h / r²), 80 ms late to the IMU (65 ms the
        // body's, 15 ms the IMU's own lag); vehicle.yaml's mast.
        let hidden = [1.4, 0.5, h / 0.49, old.0[3], old.0[4], old.0[5]];
        let drives: Vec<Drive> = (0..3).map(|k| sprung(&hidden, 0.08, 40 + k)).collect();
        let r = check_springs(Axis::Pitch, &drives, old);
        let w = spring_words(&r, h, imu_lag(text));
        assert!(r.take(), "{w:#?}");
        let (p, delay) = r.new.expect("new");
        assert!((p[0] - 1.4).abs() < 0.05, "{w:#?}");
        assert!((p[1] - 0.5).abs() < 0.05, "{w:#?}");
        assert!(((h / p[2]).sqrt() - 0.7).abs() < 0.03, "{w:#?}");
        assert!((delay - 0.08).abs() < 0.015, "{w:#?}");
        let taken = set_springs(text, Axis::Pitch, &p, delay, h, "19 Dec (test)").expect("set");
        let back = old_springs(&taken, Axis::Pitch).expect("back");
        assert!((back.0[0] - p[0]).abs() < 1e-3 && (back.1 - delay).abs() < 1e-3);
        let body = yaml_number(&taken, &["body_springs", "pitch", "delay"]).expect("delay");
        assert!((body - 0.065).abs() < 0.015, "{body}");
        let changed = text
            .lines()
            .zip(taken.lines())
            .filter(|(a, b)| a != b)
            .count();
        assert_eq!(changed, 4);
        assert_eq!(text.lines().count(), taken.lines().count());
        // The roll block is untouched.
        assert_eq!(
            old_springs(&taken, Axis::Roll),
            old_springs(text, Axis::Roll)
        );
    }

    #[test]
    fn springs_that_disagree_or_a_drive_with_no_push_are_not_taken() {
        let text = include_str!("../../config/vehicle.yaml");
        let old = old_springs(text, Axis::Pitch).expect("old");
        let a = [1.4, 0.5, 1.1, 0.0, 0.0, 0.0];
        let b = [2.4, 0.5, 1.1, 0.0, 0.0, 0.0];
        let drives = vec![
            sprung(&a, 0.05, 1),
            sprung(&a, 0.05, 2),
            sprung(&b, 0.05, 3),
        ];
        let r = check_springs(Axis::Pitch, &drives, old);
        assert!(!r.take());
        assert!(!r.checks[1].pass, "{:?}", r.checks[1]);
        let mut still = sprung(&a, 0.05, 4);
        still.speed.iter_mut().for_each(|v| *v = 0.0);
        let r = check_springs(Axis::Pitch, &[still.clone(), still.clone(), still], old);
        assert!(!r.take());
        assert!(r.fits.iter().all(Option::is_none));
    }

    #[test]
    fn yaml_numbers_by_their_path() {
        let text = "a:\n  b:\n    c: 1.5   # x\n  d: 2\nb:\n  c: 3\n";
        assert_eq!(yaml_number(text, &["a", "b", "c"]), Some(1.5));
        assert_eq!(yaml_number(text, &["b", "c"]), Some(3.0));
        assert_eq!(yaml_number(text, &["a", "c"]), None);
        let set = set_yaml_number(text, &["a", "b", "c"], 2.25, "y").expect("set");
        assert_eq!(yaml_number(&set, &["a", "b", "c"]), Some(2.25));
        assert!(set.contains("    c: 2.250   # y"));
        assert!(set_yaml_number(text, &["a", "z"], 1.0, "y").is_none());
        let car = include_str!("../../config/vehicle.yaml");
        assert_eq!(imu_mount(car), [0.012, 0.033, 0.0]);
        assert_eq!(
            imu_mount("sensors:\n  imu_link:\n    xyz: [1, 2, 3]\n"),
            [0.0; 3]
        );
    }
}
