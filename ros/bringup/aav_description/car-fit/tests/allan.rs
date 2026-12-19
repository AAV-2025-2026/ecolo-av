//! Betsi's 12 tests of the Allan maths (`tools/tests/test_allan.py`, T6.5), ported: known
//! noise comes back off the curve; repeats are counted, never dropped. The same streams and
//! the same pass marks; the noise from car-fit's own seeded generator, not NumPy's.

use std::collections::BTreeMap;
use std::f64::consts::PI;

use car_fit::allan::{self, AdevOptions, Fit, FitOptions, Reading, AXES};
use car_fit::gauss::Gauss;
use car_fit::signals::{add, sine, stream, RATE};

fn curve(x: &[f64]) -> allan::Curve {
    allan::adev(x, RATE, &AdevOptions::default()).expect("adev")
}

fn fitted(c: &allan::Curve, tau_min: f64) -> Fit {
    allan::fit(
        &c.taus,
        &c.devs,
        &FitOptions {
            tau_min,
            ..FitOptions::default()
        },
    )
    .expect("fit")
}

#[test]
fn design_stream_comes_back() {
    // The design's test: 600 s at 200 Hz; white within 10 %, walk within 30 %.
    let (white, walk) = (0.003, 0.003);
    let f = fitted(&curve(&stream(white, walk, 600.0, RATE, 1)), 0.0);
    assert!((f.white / white - 1.0).abs() < 0.10, "{f:?}");
    assert!(f.walk_reached, "{f:?}");
    assert!((f.walk / walk - 1.0).abs() < 0.30, "{f:?}");
    assert!(f.instability_reached, "{f:?}");
}

#[test]
fn white_alone_has_its_slope_and_no_walk() {
    let c = curve(&stream(0.01, 0.0, 300.0, RATE, 1));
    let s = allan::slopes(&c.taus, &c.devs);
    assert!(s[..s.len() / 2].iter().all(|v| (v + 0.5).abs() < 0.1));
    assert!(c.errs.iter().zip(&c.devs).all(|(e, d)| *e > 0.0 && e < d));
    let f = fitted(&c, 0.0);
    assert!((f.white / 0.01 - 1.0).abs() < 0.10);
    assert!(!f.walk_reached);
    assert!(!f.instability_reached);
    assert!(matches!(f.walk_from, Reading::Bound { .. }));
    assert!(f.walk_from.to_string().contains("upper bound"));
}

#[test]
fn a_walk_bound_never_rises_above_the_curve() {
    // White noise plus a 10 Hz tone: the tone's hump rises at short taus like a walk.
    let n = (600.0 * RATE) as usize;
    let x = add(
        &sine(0.002, 10.0, n, 0.0, RATE),
        &stream(0.0001, 0.0, 600.0, RATE, 1),
    );
    let c = curve(&x);
    let f = fitted(&c, 0.0);
    assert!(!f.walk_reached);
    let line: Vec<f64> = c.taus.iter().map(|t| f.walk * (t / 3.0).sqrt()).collect();
    assert!(line
        .iter()
        .zip(&c.devs)
        .all(|(l, d)| *l <= d * (1.0 + 1e-9)));
    assert!(line
        .iter()
        .zip(&c.devs)
        .any(|(l, d)| (l - d).abs() <= 1e-9 * d));
}

#[test]
fn held_values_keep_white_above_tau_min() {
    // The Yahboom sends each value 4 times: the curve bends below ~20 ms, not above.
    let x = stream(0.003, 0.0, 300.0, 50.0, 1);
    let held: Vec<f64> = x.iter().flat_map(|v| std::iter::repeat_n(*v, 4)).collect();
    let f = fitted(&curve(&held), 10.0 * 4.0 / RATE);
    assert!((f.white / 0.003 - 1.0).abs() < 0.10, "{f:?}");
}

#[test]
fn quality_counts_repeats_without_dropping_them() {
    let n = 2000;
    let t: Vec<f64> = (0..n).map(|i| i as f64 / RATE).collect();
    let flat = Gauss::new(2).normals(n / 4 * 6);
    let rows: Vec<[f64; 6]> = flat
        .chunks(6)
        .flat_map(|c| std::iter::repeat_n([c[0], c[1], 0.0, c[3], c[4], c[5]], 4))
        .collect();
    let q = allan::quality(&t, &rows, 200.0, 0.02);
    assert_eq!(q.samples, n);
    assert_eq!(q.runs, BTreeMap::from([(4, n / 4)]));
    assert!((q.new_rate - RATE / 4.0).abs() < 1.0);
    assert!(q.held);
    assert_eq!(q.suppressed, vec!["gz"]);
    assert_eq!(q.zeros[2], 1.0);
    assert_eq!((q.gaps, q.non_increasing, q.missing), (0, 0, 0));
}

#[test]
fn quality_finds_gaps_and_bad_stamps() {
    let mut t: Vec<f64> = (0..1000).map(|i| f64::from(i) / RATE).collect();
    for s in &mut t[500..] {
        *s += 0.1;
    }
    t[700] = t[699];
    let flat = Gauss::new(3).normals(6000);
    let mut rows: Vec<[f64; 6]> = flat
        .chunks(6)
        .map(|c| [c[0], c[1], c[2], c[3], c[4], c[5]])
        .collect();
    rows[10][0] = f64::NAN;
    let q = allan::quality(&t, &rows, 200.0, 0.02);
    assert_eq!(q.gaps, 1);
    assert_eq!(q.non_increasing, 1);
    assert_eq!(q.missing, 20);
    assert_eq!(q.not_finite, 1);
    assert!(!q.held);
}

fn plain_fit(white: f64, walk: f64, reached: bool) -> Fit {
    Fit {
        white,
        white_clean: true,
        white_from: Reading::Bound { tau: 1.0 },
        instability: 0.0,
        instability_tau: 0.0,
        instability_reached: true,
        walk,
        walk_reached: reached,
        walk_from: Reading::Bound { tau: 1.0 },
        slope_last: 0.0,
    }
}

#[test]
fn model_leaves_out_suppressed_axes_and_marks_bounds() {
    let mut fits: BTreeMap<&str, Fit> = AXES
        .iter()
        .map(|a| (*a, plain_fit(1.0, 2.0, true)))
        .collect();
    fits.insert("gz", plain_fit(9.0, 9.0, true));
    if let Some(f) = fits.get_mut("ay") {
        f.walk_reached = false;
    }
    let m = allan::model(&fits, &["gz"]);
    let (gyro, accel) = (m.gyro.expect("gyro"), m.accel.expect("accel"));
    assert_eq!(gyro.white, 1.0); // gz's 9.0 left out
    assert_eq!(accel.white, 1.0);
    assert!(accel.notes.contains("upper bound on ay"));
    assert!(!gyro.notes.contains("gz"));
    assert!(allan::model(&fits, &["gx", "gy", "gz"]).gyro.is_none());
    let mut unclean = plain_fit(5.0, 2.0, true);
    unclean.white_clean = false;
    fits.insert("gx", unclean);
    let gyro = allan::model(&fits, &["gz"]).gyro.expect("gyro");
    assert_eq!(gyro.white, 1.0); // gx's unclean 5.0 left out while gy is clean
    assert!(gyro.notes.contains("white without gx"));
}

#[test]
fn tilt_of_gravity() {
    let (roll, pitch, g) = allan::tilt([0.0, 0.0, 9.80665]);
    assert_eq!((roll, pitch), (0.0, 0.0));
    assert!((g - 9.80665).abs() < 1e-12);
    let (roll, _, _) = allan::tilt([0.0, 9.80665 * 0.1f64.sin(), 9.80665 * 0.1f64.cos()]);
    assert!((roll - 0.1).abs() < 1e-12);
}

#[test]
fn tone_is_found_and_sized() {
    let n = 60000;
    let mut g = Gauss::new(4);
    let noise: Vec<f64> = g.normals(n).iter().map(|v| 0.01 * v).collect();
    let x = add(&sine(0.05, 10.0, n, 0.0, RATE), &noise);
    let tn = allan::tone(&x, RATE, None, 4096, 0.1);
    assert!((tn.freq - 10.0).abs() < 0.002, "{tn:?}");
    assert!((tn.amplitude / 0.05 - 1.0).abs() < 0.02, "{tn:?}");
    assert!(tn.share > 0.9 && tn.prominence > 1000.0, "{tn:?}");
    let quiet: Vec<f64> = g.normals(n).iter().map(|v| 0.01 * v).collect();
    let q = allan::tone(&quiet, RATE, None, 4096, 0.1);
    assert!(q.share < 0.01 && q.prominence < 100.0, "{q:?}");
}

#[test]
fn tone_keeps_its_size_on_a_long_record() {
    // Two hours: the frequency must be found to well under 1/7200 Hz (found on 17 Dec).
    let n = (7200.0 * RATE) as usize;
    let noise: Vec<f64> = Gauss::new(5).normals(n).iter().map(|v| 0.01 * v).collect();
    let x = add(&sine(0.05, 10.00002, n, 0.0, RATE), &noise);
    let tn = allan::tone(&x, RATE, None, 4096, 0.1);
    assert!((tn.amplitude / 0.05 - 1.0).abs() < 0.02, "{tn:?}");
    assert!((tn.freq - 10.00002).abs() < 1e-5, "{tn:?}");
    // The module's clock wanders: sample k is not at k / rate. With the stamps, still found.
    let stamps: Vec<f64> = (0..n)
        .map(|i| {
            let t = i as f64 / RATE;
            t * (1.0 + 2e-4 * (2.0 * PI * t / 3600.0).sin())
        })
        .collect();
    let y: Vec<f64> = stamps
        .iter()
        .map(|s| 0.05 * (2.0 * PI * 10.0 * s).sin())
        .collect();
    assert!(allan::tone(&y, RATE, Some(&stamps), 4096, 0.1).amplitude > 0.049);
    assert!(allan::tone(&y, RATE, None, 4096, 0.1).amplitude < 0.045);
}

#[test]
fn a_slow_bump_does_not_pass_for_white_noise() {
    // gx on 17 Dec: a hump at tau 5-10 s whose falling side has slope -1/2 too.
    let n = (3600.0 * RATE) as usize;
    let square: Vec<f64> = (0..n)
        .map(|i| 0.0004 * (2.0 * PI * (i as f64 / RATE) / 20.0).sin().signum())
        .collect();
    let x = add(&stream(0.0001, 0.0, 3600.0, RATE, 1), &square);
    let f = fitted(&curve(&x), 0.0);
    assert!((f.white / 0.0001 - 1.0).abs() < 0.15, "{f:?}");
    assert!(f.white_clean, "{f:?}");
}

#[test]
fn whole_periods_hide_a_tone_without_subtracting_it() {
    // 17 Dec: a steady 10 Hz tone ten times the white noise's spread on each reading.
    let n = (1800.0 * RATE) as usize;
    let white = 0.0006;
    let x = add(
        &stream(white, 0.0, 1800.0, RATE, 1),
        &sine(0.055, 10.0, n, 0.3, RATE),
    );
    let plain = fitted(&curve(&x), 0.2);
    let nulled_curve = allan::adev(
        &x,
        RATE,
        &AdevOptions {
            period: Some(0.1),
            ..AdevOptions::default()
        },
    )
    .expect("adev");
    assert!(nulled_curve
        .taus
        .iter()
        .all(|t| ((t / 0.1).round() - t / 0.1).abs() < 1e-9));
    let nulled = fitted(&nulled_curve, 0.2);
    assert!((nulled.white / white - 1.0).abs() < 0.10, "{nulled:?}");
    assert!(plain.white > 1.1 * white, "{plain:?}");
}
