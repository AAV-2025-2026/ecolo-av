//! One still recording's whole Allan report: what `tools/allan.py` wrote (Betsi's tool,
//! T6.5, 17 Dec), in Rust.
//!
//! | Item | Does |
//! |---|---|
//! | [`analyse`] | the recording's health, each axis's curve, fit and strongest line; a steady tone's whole periods ("intrinsic"); gravity's tilt; the model's keys |
//! | [`report_json`] | `report.json`: the same keys as the Python's |
//! | [`model_text`] | `imu_yahboom.yaml`'s measured part, for a person to copy in |
//! | [`svg`] | `allan.svg`: the gyro's and the accelerometer's curves, error bars, the white (dotted) and walk (dashed) lines, the whole-period rings |
//!
//! Nothing is dropped or subtracted: a held value is counted, a tone is reported.

use std::collections::BTreeMap;
use std::fmt::Write as _;

use crate::allan::{
    self, AdevOptions, AllanError, Curve, Fit, FitOptions, Model, Quality, Tone, AXES,
};

/// A line holding over 10 % of an axis's spread...
pub const TONE_SHARE: f64 = 0.1;
/// ...and standing 1000 times over the spectrum's median is a steady tone.
pub const TONE_PROMINENCE: f64 = 1000.0;
/// Welch's segment for [`allan::tone`], samples.
pub const TONE_SEGMENT: usize = 4096;
/// Hz: lines below this are drift, not a tone.
pub const TONE_FLOOR: f64 = 0.1;

/// Everything one still recording says.
#[derive(Debug, Clone)]
pub struct Analysis {
    /// The recording's health.
    pub quality: Quality,
    /// s: the shortest tau fitted.
    pub tau_min: f64,
    /// Each axis's curve (suppressed axes left out).
    pub curves: BTreeMap<&'static str, Curve>,
    /// Each axis's numbers off its plain curve: what the car's filters get ("operational").
    pub fits: BTreeMap<&'static str, Fit>,
    /// Each axis's strongest line.
    pub tones: BTreeMap<&'static str, Tone>,
    /// The axes whose line is a steady tone.
    pub strong: Vec<&'static str>,
    /// s: the loudest tone's period, if there is one.
    pub period: Option<f64>,
    /// Each axis's curve at whole tone periods only.
    pub nulled: BTreeMap<&'static str, Curve>,
    /// The numbers off those (the sensor alone); the plain fits when there is no tone.
    pub intrinsic: BTreeMap<&'static str, Fit>,
    /// Gravity's roll, pitch (rad) and length (m/s²).
    pub gravity: (f64, f64, f64),
    /// The model file's keys, from `intrinsic`.
    pub model: Model,
}

/// The whole report from stamps `t` (s) and rows (gx, gy, gz, ax, ay, az), as
/// `tools/allan.py`: `expect_rate` (Hz) for the missing count; `tau_min` (s), or ten
/// times the time one value is held.
///
/// # Errors
///
/// An axis too short for a curve, or with too few taus to fit.
pub fn analyse(
    t: &[f64],
    rows: &[[f64; 6]],
    expect_rate: f64,
    tau_min: Option<f64>,
) -> Result<Analysis, AllanError> {
    let quality = allan::quality(t, rows, expect_rate, 0.02);
    let rate = quality.rate;
    let held = if quality.new_rate > 0.0 {
        rate / quality.new_rate
    } else {
        1.0
    };
    let tau_min = tau_min.unwrap_or(10.0 * held / rate);
    let options = FitOptions {
        tau_min,
        ..FitOptions::default()
    };
    let column = |i: usize| -> Vec<f64> { rows.iter().map(|r| r[i]).collect() };
    let used: Vec<(usize, &'static str)> = AXES
        .iter()
        .enumerate()
        .filter(|(_, a)| !quality.suppressed.contains(a))
        .map(|(i, a)| (i, *a))
        .collect();
    let (mut curves, mut fits, mut tones) = (BTreeMap::new(), BTreeMap::new(), BTreeMap::new());
    for &(i, name) in &used {
        let x = column(i);
        tones.insert(
            name,
            allan::tone(&x, rate, Some(t), TONE_SEGMENT, TONE_FLOOR),
        );
        let c = allan::adev(&x, rate, &AdevOptions::default())?;
        fits.insert(name, allan::fit(&c.taus, &c.devs, &options)?);
        curves.insert(name, c);
    }
    // A steady tone (17 Dec: 10 Hz on every axis) is not the sensor's noise. The curve at
    // whole multiples of its period shows the noise without it.
    let strong: Vec<&'static str> = used
        .iter()
        .map(|(_, n)| *n)
        .filter(|n| tones[n].share > TONE_SHARE && tones[n].prominence > TONE_PROMINENCE)
        .collect();
    let loudest = strong
        .iter()
        .map(|n| tones[n])
        .fold(None::<Tone>, |best, tn| match best {
            Some(b) if b.prominence >= tn.prominence => Some(b),
            _ => Some(tn),
        });
    let period = loudest.map(|tn| 1.0 / tn.freq);
    let (mut nulled, mut intrinsic) = (BTreeMap::new(), fits.clone());
    if let Some(p) = period {
        intrinsic.clear();
        let options = FitOptions {
            tau_min: tau_min.max(p),
            ..FitOptions::default()
        };
        for &(i, name) in &used {
            let c = allan::adev(
                &column(i),
                rate,
                &AdevOptions {
                    period: Some(p),
                    ..AdevOptions::default()
                },
            )?;
            intrinsic.insert(name, allan::fit(&c.taus, &c.devs, &options)?);
            nulled.insert(name, c);
        }
    }
    let m = quality.mean;
    let gravity = allan::tilt([m[3], m[4], m[5]]);
    let keyed: BTreeMap<&str, Fit> = intrinsic.iter().map(|(k, v)| (*k, v.clone())).collect();
    let model = allan::model(&keyed, &quality.suppressed);
    Ok(Analysis {
        quality,
        tau_min,
        curves,
        fits,
        tones,
        strong,
        period,
        nulled,
        intrinsic,
        gravity,
        model,
    })
}

/// A number as JSON: a non-finite one is `null`.
fn num(x: f64) -> String {
    if x.is_finite() {
        format!("{x:?}")
    } else {
        "null".into()
    }
}

/// A string as JSON.
fn text(s: &str) -> String {
    let mut out = String::from("\"");
    for c in s.chars() {
        match c {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            c if u32::from(c) < 0x20 => {
                let _ = write!(out, "\\u{:04x}", u32::from(c));
            }
            c => out.push(c),
        }
    }
    out.push('"');
    out
}

/// `{"gx": .., ...}` over the axes in order, those `get` gives.
fn by_axis(get: impl Fn(usize, &str) -> Option<String>) -> String {
    let parts: Vec<String> = AXES
        .iter()
        .enumerate()
        .filter_map(|(i, a)| get(i, a).map(|v| format!("{}: {v}", text(a))))
        .collect();
    format!("{{{}}}", parts.join(", "))
}

fn fit_json(f: &Fit) -> String {
    format!(
        "{{\"white\": {}, \"white_clean\": {}, \"white_from\": {}, \"instability\": {}, \
         \"instability_tau\": {}, \"instability_reached\": {}, \"walk\": {}, \
         \"walk_reached\": {}, \"walk_from\": {}, \"slope_last\": {}}}",
        num(f.white),
        f.white_clean,
        text(&f.white_from.to_string()),
        num(f.instability),
        num(f.instability_tau),
        f.instability_reached,
        num(f.walk),
        f.walk_reached,
        text(&f.walk_from.to_string()),
        num(f.slope_last)
    )
}

fn fits_json(fits: &BTreeMap<&'static str, Fit>) -> String {
    by_axis(|_, a| fits.get(a).map(fit_json))
}

/// `report.json`, with `tools/allan.py`'s keys: input, topic, tau_min, quality, fits,
/// tones, tone_period, intrinsic (null without a tone), gravity, model.
#[must_use]
pub fn report_json(a: &Analysis, input: &str, topic: &str, source: &str) -> String {
    let q = &a.quality;
    let runs: Vec<String> = q
        .runs
        .iter()
        .map(|(k, n)| format!("\"{k}\": {n}"))
        .collect();
    let suppressed: Vec<String> = q.suppressed.iter().map(|s| text(s)).collect();
    let quality = format!(
        "{{\"samples\": {}, \"seconds\": {}, \"rate\": {}, \"step_median\": {}, \
         \"step_min\": {}, \"step_max\": {}, \"non_increasing\": {}, \"gaps\": {}, \
         \"missing\": {}, \"not_finite\": {}, \"new_values\": {}, \"new_rate\": {}, \
         \"runs\": {{{}}}, \"held\": {}, \"zeros\": {}, \"spread\": {}, \"suppressed\": [{}], \
         \"mean\": {}}}",
        q.samples,
        num(q.seconds),
        num(q.rate),
        num(q.step_median),
        num(q.step_min),
        num(q.step_max),
        q.non_increasing,
        q.gaps,
        q.missing,
        q.not_finite,
        q.new_values,
        num(q.new_rate),
        runs.join(", "),
        q.held,
        by_axis(|i, _| Some(num(q.zeros[i]))),
        by_axis(|i, _| Some(num(q.spread[i]))),
        suppressed.join(", "),
        by_axis(|i, _| Some(num(q.mean[i]))),
    );
    let tones = by_axis(|_, n| {
        a.tones.get(n).map(|t| {
            format!(
                "{{\"freq\": {}, \"amplitude\": {}, \"share\": {}, \"prominence\": {}}}",
                num(t.freq),
                num(t.amplitude),
                num(t.share),
                num(t.prominence)
            )
        })
    });
    let mut model = format!("{{\"source\": {}", text(source));
    let mut notes = Vec::new();
    for (name, s) in [("gyro", &a.model.gyro), ("accel", &a.model.accel)] {
        match s {
            Some(s) => {
                let _ = write!(
                    model,
                    ", \"{name}_white\": {}, \"{name}_bias_walk\": {}",
                    num(s.white),
                    num(s.bias_walk)
                );
                notes.push(format!("\"{name}\": {}", text(&s.notes)));
            }
            None => notes.push(format!(
                "\"{name}\": \"every axis suppressed or missing: not measured\""
            )),
        }
    }
    let _ = write!(model, ", \"notes\": {{{}}}}}", notes.join(", "));
    let (roll, pitch, g) = a.gravity;
    format!(
        "{{\n \"input\": {},\n \"topic\": {},\n \"tau_min\": {},\n \"quality\": {},\n \
         \"fits\": {},\n \"tones\": {},\n \"tone_period\": {},\n \"intrinsic\": {},\n \
         \"gravity\": {{\"roll\": {}, \"pitch\": {}, \"g\": {}}},\n \"model\": {}\n}}\n",
        text(input),
        text(topic),
        num(a.tau_min),
        quality,
        fits_json(&a.fits),
        tones,
        a.period.map_or("null".into(), num),
        if a.period.is_some() {
            fits_json(&a.intrinsic)
        } else {
            "null".into()
        },
        num(roll),
        num(pitch),
        num(g),
        model
    )
}

/// Python's `{:.3g}`: three significant figures, trailing zeros dropped, an exponent
/// below 1e-4 or from 1e3.
#[must_use]
pub fn g3(x: f64) -> String {
    if !x.is_finite() {
        return if x.is_nan() {
            "nan".into()
        } else if x > 0.0 {
            "inf".into()
        } else {
            "-inf".into()
        };
    }
    if x == 0.0 {
        return "0".into();
    }
    let sci = format!("{x:.2e}");
    let (mantissa, exp) = sci.split_once('e').unwrap_or((sci.as_str(), "0"));
    let exp: i32 = exp.parse().unwrap_or(0);
    let trim = |s: &str| -> String {
        if s.contains('.') {
            s.trim_end_matches('0').trim_end_matches('.').to_string()
        } else {
            s.to_string()
        }
    };
    if !(-4..3).contains(&exp) {
        let sign = if exp < 0 { '-' } else { '+' };
        format!("{}e{sign}{:02}", trim(mantissa), exp.abs())
    } else {
        let decimals = usize::try_from(2 - exp).unwrap_or(0);
        trim(&format!("{x:.decimals$}"))
    }
}

/// `imu_yahboom.yaml`'s measured part, as text for a person to copy in (the file itself is
/// never changed): `src` is the recording's name.
#[must_use]
pub fn model_text(a: &Analysis, src: &str, source: &str) -> String {
    let axes = |fs: &BTreeMap<&'static str, Fit>, key: fn(&Fit) -> f64| {
        let parts: Vec<String> = AXES
            .iter()
            .filter_map(|n| fs.get(n).map(|f| format!("{n}: {}", g3(key(f)))))
            .collect();
        format!("{{{}}}", parts.join(", "))
    };
    let q = &a.quality;
    let mut l = vec![
        format!("# Measured by car-fit allan from {src}. Copy by hand into"),
        "# ros/bringup/aav_description/config/sensors/imu_yahboom.yaml; keep its".into(),
        "# bias_start and gm keys (an Allan curve does not give them).".into(),
        format!("source: \"{source}\""),
    ];
    for (name, s) in [("gyro", &a.model.gyro), ("accel", &a.model.accel)] {
        if let Some(s) = s {
            l.push(format!("{name}_white: {}", g3(s.white)));
            l.push(format!("{name}_bias_walk: {}", g3(s.bias_walk)));
        }
    }
    for (name, s) in [("gyro", &a.model.gyro), ("accel", &a.model.accel)] {
        match s {
            Some(s) => l.push(format!("# {name}: {}", s.notes)),
            None => l.push(format!(
                "# {name}: every axis suppressed or missing: not measured"
            )),
        }
    }
    let strong = a.period.is_some();
    l.push("measured:".into());
    l.push(format!("  seconds: {:.0}", q.seconds));
    l.push(format!("  new_values_per_s: {:.1}", q.new_rate));
    l.push(format!("  suppressed: [{}]", q.suppressed.join(", ")));
    l.push(if strong { "  intrinsic:" } else { "  allan:" }.into());
    l.push(format!(
        "    noise_density: {}",
        axes(&a.intrinsic, |f| f.white)
    ));
    l.push(format!(
        "    bias_instability: {}",
        axes(&a.intrinsic, |f| f.instability)
    ));
    l.push(format!("    bias_walk: {}", axes(&a.intrinsic, |f| f.walk)));
    if let Some(p) = a.period {
        l.push("  operational:".into());
        l.push(format!("    noise_density: {}", axes(&a.fits, |f| f.white)));
        l.push(format!(
            "    bias_instability: {}",
            axes(&a.fits, |f| f.instability)
        ));
        l.push(format!("    bias_walk: {}", axes(&a.fits, |f| f.walk)));
        l.push("  tone:".into());
        l.push(format!("    freq: {:.4}", 1.0 / p));
        let amps: Vec<String> = AXES
            .iter()
            .filter_map(|n| a.tones.get(n).map(|t| format!("{n}: {}", g3(t.amplitude))))
            .collect();
        l.push(format!("    amplitude: {{{}}}", amps.join(", ")));
    }
    l.join("\n") + "\n"
}

/// The three series' colours, in fixed order (the dataviz palette's first slots, checked
/// for colour blindness on white).
const COLOURS: [&str; 3] = ["#257de0", "#f47230", "#00b894"];
const W: f64 = 1200.0;
const H: f64 = 520.0;

/// One log-log panel's box and ranges (decades).
struct Panel {
    left: f64,
    top: f64,
    width: f64,
    height: f64,
    x: (f64, f64),
    y: (f64, f64),
}

impl Panel {
    fn px(&self, tau: f64) -> f64 {
        self.left + (tau.log10() - self.x.0) / (self.x.1 - self.x.0) * self.width
    }
    fn py(&self, dev: f64) -> f64 {
        self.top + self.height - (dev.log10() - self.y.0) / (self.y.1 - self.y.0) * self.height
    }
    fn path(&self, pts: impl Iterator<Item = (f64, f64)>) -> String {
        pts.filter(|(t, d)| *t > 0.0 && *d > 0.0)
            .enumerate()
            .map(|(k, (t, d))| {
                format!(
                    "{}{:.1},{:.1}",
                    if k == 0 { "M" } else { "L" },
                    self.px(t),
                    self.py(d)
                )
            })
            .collect::<Vec<_>>()
            .join(" ")
    }
}

/// The decades around every positive value.
fn decades(values: impl Iterator<Item = f64>) -> (f64, f64) {
    let (lo, hi) = values
        .filter(|v| *v > 0.0 && v.is_finite())
        .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), v| {
            (lo.min(v), hi.max(v))
        });
    if lo.is_finite() {
        let (a, b) = (lo.log10().floor(), hi.log10().ceil());
        (a, if b > a { b } else { a + 1.0 })
    } else {
        (-3.0, 0.0)
    }
}

/// `allan.svg`: two log-log panels, the gyro (rad/s) and the accelerometer (m/s²); each
/// axis's curve with its error bars, its white line (dotted, `white/√τ`) and walk line
/// (dashed, `walk·√(τ/3)`), and with a tone, its whole-period curve as rings.
#[must_use]
pub fn svg(a: &Analysis, title: &str) -> String {
    let mut s = format!(
        "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"{W}\" height=\"{H}\" \
         viewBox=\"0 0 {W} {H}\" font-family=\"sans-serif\" font-size=\"13\">\n\
         <rect width=\"{W}\" height=\"{H}\" fill=\"#ffffff\"/>\n\
         <text x=\"{}\" y=\"26\" text-anchor=\"middle\" font-size=\"16\" fill=\"#191919\">{}</text>\n",
        W / 2.0,
        escape(title)
    );
    let panels = [
        (
            &AXES[..3],
            "rad/s",
            "gyro (dotted: white, dashed: walk; rings: whole tone periods)",
        ),
        (&AXES[3..], "m/s²", "accelerometer"),
    ];
    for (k, (names, unit, heading)) in panels.iter().enumerate() {
        let curves: Vec<(usize, &str, &Curve)> = names
            .iter()
            .enumerate()
            .filter_map(|(c, n)| a.curves.get(n).map(|cv| (c, *n, cv)))
            .collect();
        let all = || curves.iter().flat_map(|(_, _, c)| c.taus.iter().copied());
        let devs = || {
            curves.iter().flat_map(|(_, _, c)| {
                c.devs
                    .iter()
                    .zip(&c.errs)
                    .flat_map(|(d, e)| [*d, d + e, d - e])
            })
        };
        let p = Panel {
            left: 90.0 + k as f64 * 600.0,
            top: 70.0,
            width: 480.0,
            height: 380.0,
            x: decades(all()),
            y: decades(devs()),
        };
        let _ = writeln!(
            s,
            "<text x=\"{}\" y=\"56\" text-anchor=\"middle\" fill=\"#191919\">{}</text>",
            p.left + p.width / 2.0,
            escape(heading)
        );
        let _ = writeln!(
            s,
            "<clipPath id=\"c{k}\"><rect x=\"{}\" y=\"{}\" width=\"{}\" height=\"{}\"/></clipPath>",
            p.left, p.top, p.width, p.height
        );
        // The grid: a line each decade, recessive.
        let mut e = p.x.0;
        while e <= p.x.1 + 1e-9 {
            let x = p.px(10f64.powf(e));
            let _ = writeln!(
                s,
                "<line x1=\"{x:.1}\" y1=\"{}\" x2=\"{x:.1}\" y2=\"{}\" stroke=\"#e6e6e6\"/>\
                 <text x=\"{x:.1}\" y=\"{}\" text-anchor=\"middle\" fill=\"#666666\">1e{e}</text>",
                p.top,
                p.top + p.height,
                p.top + p.height + 18.0
            );
            e += 1.0;
        }
        let mut e = p.y.0;
        while e <= p.y.1 + 1e-9 {
            let y = p.py(10f64.powf(e));
            let _ = writeln!(
                s,
                "<line x1=\"{}\" y1=\"{y:.1}\" x2=\"{}\" y2=\"{y:.1}\" stroke=\"#e6e6e6\"/>\
                 <text x=\"{}\" y=\"{:.1}\" text-anchor=\"end\" fill=\"#666666\">1e{e}</text>",
                p.left,
                p.left + p.width,
                p.left - 6.0,
                y + 4.0
            );
            e += 1.0;
        }
        let _ = writeln!(
            s,
            "<rect x=\"{}\" y=\"{}\" width=\"{}\" height=\"{}\" fill=\"none\" stroke=\"#999999\"/>\
             <text x=\"{}\" y=\"{}\" text-anchor=\"middle\" fill=\"#191919\">tau (s)</text>\
             <text transform=\"translate({},{}) rotate(-90)\" text-anchor=\"middle\" fill=\"#191919\">Allan deviation ({unit})</text>",
            p.left,
            p.top,
            p.width,
            p.height,
            p.left + p.width / 2.0,
            p.top + p.height + 40.0,
            p.left - 62.0,
            p.top + p.height / 2.0
        );
        let _ = writeln!(s, "<g clip-path=\"url(#c{k})\" fill=\"none\">");
        for (c, name, curve) in &curves {
            let colour = COLOURS[*c];
            for ((t, d), e) in curve.taus.iter().zip(&curve.devs).zip(&curve.errs) {
                let lo = if d - e > 0.0 {
                    p.py(d - e)
                } else {
                    p.top + p.height
                };
                let _ = writeln!(
                    s,
                    "<line x1=\"{x:.1}\" y1=\"{lo:.1}\" x2=\"{x:.1}\" y2=\"{:.1}\" stroke=\"{colour}\" stroke-opacity=\"0.5\"/>",
                    p.py(d + e),
                    x = p.px(*t)
                );
            }
            let _ = writeln!(
                s,
                "<path d=\"{}\" stroke=\"{colour}\" stroke-width=\"2\"/>",
                p.path(curve.taus.iter().copied().zip(curve.devs.iter().copied()))
            );
            if let Some(f) = a.fits.get(name) {
                let ends = [10f64.powf(p.x.0), 10f64.powf(p.x.1)];
                let white = p.path(ends.iter().map(|t| (*t, f.white / t.sqrt())));
                let walk = p.path(ends.iter().map(|t| (*t, f.walk * (t / 3.0).sqrt())));
                let _ = writeln!(
                    s,
                    "<path d=\"{white}\" stroke=\"{colour}\" stroke-dasharray=\"2,3\"/>\
                     <path d=\"{walk}\" stroke=\"{colour}\" stroke-dasharray=\"8,4\"/>"
                );
            }
            if let Some(n) = a.nulled.get(name) {
                for (t, d) in n.taus.iter().zip(&n.devs).filter(|(_, d)| **d > 0.0) {
                    let _ = writeln!(
                        s,
                        "<circle cx=\"{:.1}\" cy=\"{:.1}\" r=\"4\" stroke=\"{colour}\"/>",
                        p.px(*t),
                        p.py(*d)
                    );
                }
            }
        }
        s.push_str("</g>\n");
        // The legend, top right inside the panel: the axis's name beside its colour.
        for (row, (c, name, _)) in curves.iter().enumerate() {
            let y = p.top + 18.0 + row as f64 * 18.0;
            let x = p.left + p.width - 70.0;
            let _ = writeln!(
                s,
                "<line x1=\"{x}\" y1=\"{y}\" x2=\"{}\" y2=\"{y}\" stroke=\"{}\" stroke-width=\"2\"/>\
                 <text x=\"{}\" y=\"{}\" fill=\"#191919\">{name}</text>",
                x + 20.0,
                COLOURS[*c],
                x + 26.0,
                y + 4.0
            );
        }
    }
    s.push_str("</svg>\n");
    s
}

fn escape(s: &str) -> String {
    s.replace('&', "&amp;")
        .replace('<', "&lt;")
        .replace('>', "&gt;")
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn three_figures_as_python_writes_them() {
        for (x, want) in [
            (0.0, "0"),
            (1.0, "1"),
            (0.00312345, "0.00312"),
            (0.0000312345, "3.12e-05"),
            (1234.0, "1.23e+03"),
            (12.5, "12.5"),
            (0.1, "0.1"),
            (999.9, "1e+03"),
            (-0.0005, "-0.0005"),
        ] {
            assert_eq!(g3(x), want, "{x}");
        }
    }

    #[test]
    fn json_text_is_escaped_and_nan_is_null() {
        assert_eq!(text("a\"b\\c\n"), "\"a\\\"b\\\\c\\u000a\"");
        assert_eq!(num(f64::NAN), "null");
        assert_eq!(num(0.5), "0.5");
    }
}
