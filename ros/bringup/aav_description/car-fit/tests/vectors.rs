//! car-fit against the Python tools' own answers (`tests/vectors.json`, written by
//! `gen_vectors.py` from `tools/allan_core.py` and `tools/fit_springs.py`; all three at the
//! git tag `save/allan-python-2026-12-19`, the file frozen since): every number to 1e-9.

use std::collections::BTreeMap;

use car_fit::allan::{self, AdevOptions, FitOptions, AXES};
use car_fit::gauss::Gauss;
use car_fit::signals::{add, drive, sine, stream, RATE};
use car_fit::springs;
use serde_json::Value;

fn vectors() -> Value {
    let text = std::fs::read_to_string(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/vectors.json"))
        .expect("tests/vectors.json: run gen_vectors.py");
    serde_json::from_str(&text).expect("vectors.json is JSON")
}

#[track_caller]
fn same(got: f64, want: &Value, what: &str) {
    let want = want.as_f64().unwrap_or(f64::NAN);
    assert!(
        (got - want).abs() <= 1e-9 * want.abs() + 1e-12,
        "{what}: {got} against the Python's {want}"
    );
}

fn list(v: &Value) -> Vec<f64> {
    v.as_array()
        .map(|a| a.iter().filter_map(Value::as_f64).collect())
        .unwrap_or_default()
}

#[test]
fn the_generator_is_the_pythons() {
    let v = vectors();
    let mut g = Gauss::new(0);
    for want in v["gauss"]["u64"].as_array().into_iter().flatten() {
        assert_eq!(g.next_u64().to_string(), want.as_str().unwrap_or(""));
    }
    let mut g = Gauss::new(5);
    for want in v["gauss"]["normals_seed_5"]
        .as_array()
        .into_iter()
        .flatten()
    {
        same(g.normal(), want, "normal");
    }
}

fn fit_matches(f: &allan::Fit, want: &Value, name: &str) {
    same(f.white, &want["white"], &format!("{name} white"));
    same(
        f.instability,
        &want["instability"],
        &format!("{name} instability"),
    );
    same(
        f.instability_tau,
        &want["instability_tau"],
        &format!("{name} instability_tau"),
    );
    same(f.walk, &want["walk"], &format!("{name} walk"));
    same(
        f.slope_last,
        &want["slope_last"],
        &format!("{name} slope_last"),
    );
    assert_eq!(Some(f.white_clean), want["white_clean"].as_bool(), "{name}");
    assert_eq!(
        Some(f.walk_reached),
        want["walk_reached"].as_bool(),
        "{name}"
    );
    assert_eq!(
        Some(f.instability_reached),
        want["instability_reached"].as_bool(),
        "{name}"
    );
}

fn allan_stream(case: &Value) -> Vec<f64> {
    let num = |k: &str| case[k].as_f64().unwrap_or(0.0);
    let rate = case["rate"].as_f64().unwrap_or(RATE);
    let mut x = stream(
        num("white"),
        num("walk"),
        num("seconds"),
        rate,
        case["seed"].as_u64().unwrap_or(0),
    );
    if let Some(r) = case["repeat"].as_u64() {
        x = x
            .iter()
            .flat_map(|v| std::iter::repeat_n(*v, r as usize))
            .collect();
    }
    if let Some(t) = case["tone"].as_array() {
        let t: Vec<f64> = t.iter().filter_map(Value::as_f64).collect();
        let n = x.len();
        x = add(&x, &sine(t[0], t[1], n, t[2], RATE));
    }
    x
}

#[test]
fn allan_curves_and_fits_are_the_pythons() {
    let v = vectors();
    let cases = v["allan"].as_array().expect("allan cases");
    let mut fits = BTreeMap::new();
    for (i, case) in cases.iter().enumerate() {
        let name = case["name"].as_str().unwrap_or("?");
        let x = allan_stream(case);
        let options = AdevOptions {
            period: case["period"].as_f64(),
            ..AdevOptions::default()
        };
        let c = allan::adev(&x, RATE, &options).expect("adev");
        let want = &case["curve"];
        assert_eq!(c.taus.len(), list(&want["taus"]).len(), "{name}: taus");
        for (k, (t, d)) in c.taus.iter().zip(&c.devs).enumerate() {
            same(*t, &want["taus"][k], &format!("{name} tau {k}"));
            same(*d, &want["devs"][k], &format!("{name} dev {k}"));
            same(c.errs[k], &want["errs"][k], &format!("{name} err {k}"));
        }
        let fo = FitOptions {
            tau_min: case["tau_min"].as_f64().unwrap_or(0.0),
            ..FitOptions::default()
        };
        let f = allan::fit(&c.taus, &c.devs, &fo).expect("fit");
        fit_matches(&f, &case["fit"], name);
        if case.get("plain_fit").is_some() {
            let plain = allan::adev(&x, RATE, &AdevOptions::default()).expect("adev");
            let pf = allan::fit(&plain.taus, &plain.devs, &fo).expect("fit");
            fit_matches(&pf, &case["plain_fit"], &format!("{name} plain"));
        }
        let tn = allan::tone(&x, RATE, None, 4096, 0.1);
        let w = &case["tone_found"];
        same(tn.freq, &w["freq"], &format!("{name} tone freq"));
        same(
            tn.amplitude,
            &w["amplitude"],
            &format!("{name} tone amplitude"),
        );
        same(tn.share, &w["share"], &format!("{name} tone share"));
        same(
            tn.prominence,
            &w["prominence"],
            &format!("{name} tone prominence"),
        );
        fits.insert(AXES[i % cases.len()], f);
    }
    // model(): the cases' fits as six axes, gz suppressed.
    let fits: BTreeMap<&str, allan::Fit> = AXES
        .iter()
        .enumerate()
        .map(|(i, a)| {
            let case = &cases[i % cases.len()];
            let x = allan_stream(case);
            let options = AdevOptions {
                period: case["period"].as_f64(),
                ..AdevOptions::default()
            };
            let c = allan::adev(&x, RATE, &options).expect("adev");
            let fo = FitOptions {
                tau_min: case["tau_min"].as_f64().unwrap_or(0.0),
                ..FitOptions::default()
            };
            (*a, allan::fit(&c.taus, &c.devs, &fo).expect("fit"))
        })
        .collect();
    let m = allan::model(&fits, &["gz"]);
    let want = &v["model"]["model"];
    let gyro = m.gyro.expect("gyro");
    let accel = m.accel.expect("accel");
    same(gyro.white, &want["gyro_white"], "gyro_white");
    same(gyro.bias_walk, &want["gyro_bias_walk"], "gyro_bias_walk");
    same(accel.white, &want["accel_white"], "accel_white");
    same(accel.bias_walk, &want["accel_bias_walk"], "accel_bias_walk");
    assert_eq!(gyro.notes, want["notes"]["gyro"].as_str().unwrap_or(""));
    assert_eq!(accel.notes, want["notes"]["accel"].as_str().unwrap_or(""));
}

#[test]
fn quality_is_the_pythons() {
    let v = vectors();
    let want = &v["quality"]["quality"];
    let n = 2000;
    let mut g = Gauss::new(9);
    let flat = g.normals(n / 4 * 6);
    let mut t: Vec<f64> = (0..n).map(|i| i as f64 / RATE).collect();
    for s in &mut t[1500..] {
        *s += 0.1;
    }
    t[1700] = t[1699];
    let mut rows: Vec<[f64; 6]> = flat
        .chunks(6)
        .flat_map(|c| {
            let r = [c[0], c[1], 0.0, c[3], c[4], c[5]];
            std::iter::repeat_n(r, 4)
        })
        .collect();
    rows[10][0] = f64::NAN;
    let q = allan::quality(&t, &rows, 200.0, 0.02);
    assert_eq!(Some(q.samples as u64), want["samples"].as_u64());
    for (k, got) in [
        ("seconds", q.seconds),
        ("rate", q.rate),
        ("step_median", q.step_median),
        ("step_min", q.step_min),
        ("step_max", q.step_max),
        ("new_rate", q.new_rate),
    ] {
        same(got, &want[k], k);
    }
    for (k, got) in [
        ("non_increasing", q.non_increasing),
        ("gaps", q.gaps),
        ("missing", q.missing),
        ("not_finite", q.not_finite),
        ("new_values", q.new_values),
    ] {
        assert_eq!(Some(got as u64), want[k].as_u64(), "{k}");
    }
    assert_eq!(Some(q.held), want["held"].as_bool());
    for (i, a) in AXES.iter().enumerate() {
        same(q.zeros[i], &want["zeros"][a], &format!("zeros {a}"));
        same(q.spread[i], &want["spread"][a], &format!("spread {a}"));
        same(q.mean[i], &want["mean"][a], &format!("mean {a}"));
    }
    let runs: BTreeMap<String, u64> = q
        .runs
        .iter()
        .map(|(k, v)| (k.to_string(), *v as u64))
        .collect();
    let want_runs: BTreeMap<String, u64> = want["runs"]
        .as_object()
        .into_iter()
        .flatten()
        .map(|(k, v)| (k.clone(), v.as_u64().unwrap_or(0)))
        .collect();
    assert_eq!(runs, want_runs);
    let suppressed: Vec<&str> = want["suppressed"]
        .as_array()
        .into_iter()
        .flatten()
        .filter_map(Value::as_str)
        .collect();
    assert_eq!(q.suppressed, suppressed);
}

#[test]
fn the_tone_with_and_without_stamps_is_the_pythons() {
    let v = vectors();
    let n = 60000;
    let tt: Vec<f64> = (0..n).map(|i| i as f64 / RATE).collect();
    let stamps: Vec<f64> = tt
        .iter()
        .map(|t| t * (1.0 + 2e-4 * (2.0 * std::f64::consts::PI * t / 60.0).sin()))
        .collect();
    let noise = Gauss::new(11).normals(n);
    let x: Vec<f64> = stamps
        .iter()
        .zip(&noise)
        .map(|(s, e)| 0.05 * (2.0 * std::f64::consts::PI * 10.0 * s).sin() + 0.01 * e)
        .collect();
    for (key, tn) in [
        (
            "with_stamps",
            allan::tone(&x, RATE, Some(&stamps), 4096, 0.1),
        ),
        ("without", allan::tone(&x, RATE, None, 4096, 0.1)),
    ] {
        let w = &v["tone"][key];
        same(tn.freq, &w["freq"], key);
        same(tn.amplitude, &w["amplitude"], key);
        same(tn.share, &w["share"], key);
        same(tn.prominence, &w["prominence"], key);
    }
}

#[test]
fn fit_springs_is_the_pythons() {
    let v = vectors();
    for case in v["springs"].as_array().into_iter().flatten() {
        let name = case["name"].as_str().unwrap_or("?");
        let d = &case["drive"];
        let [t, gx, gy, speed, yaw] = drive(
            40.0,
            d["noise"].as_f64().unwrap_or(0.0),
            d["mast"].as_bool().unwrap_or(true),
            3,
        );
        let smooth = case["mast_smooth"].as_f64().unwrap_or(0.0);
        let found = springs::fit(&t, &gx, &gy, &speed, &yaw, smooth);
        for (key, got) in [
            ("pitch", found.pitch),
            ("roll", found.roll),
            ("mast_pitch", found.mast_pitch),
            ("mast_roll", found.mast_roll),
        ] {
            let want = &case["fit"][key];
            let got = got.expect(key);
            same(
                got.frequency,
                &want["frequency"],
                &format!("{name} {key} frequency"),
            );
            same(
                got.damping,
                &want["damping"],
                &format!("{name} {key} damping"),
            );
            same(got.gain, &want["gain"], &format!("{name} {key} gain"));
            same(got.rms, &want["rms"], &format!("{name} {key} rms"));
            assert_eq!(
                Some(got.steps as u64),
                want["steps"].as_u64(),
                "{name} {key}"
            );
            assert_eq!(
                Some(got.doubt.is_some()),
                want["doubtful"].as_bool(),
                "{name} {key}"
            );
        }
        let lines: Vec<String> = case["yaml"]
            .as_array()
            .into_iter()
            .flatten()
            .filter_map(|l| l.as_str().map(String::from))
            .collect();
        assert_eq!(springs::yaml_lines(&found, 0.55), lines, "{name}");
    }
}
