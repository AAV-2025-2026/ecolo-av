//! The whole Allan report (`tools/allan.py`'s, ported): a still recording with a steady
//! tone gives its period and the intrinsic numbers; a quiet one none; `report.json` holds
//! the Python's keys; the picture draws every axis. Matched to the Python on 19 Dec
//! (synthetic `.npz` files and a Ravensim still recording: every number to 1e-9).

use car_fit::report::{self, analyse};
use car_fit::signals::{add, sine, stream, RATE};

/// 300 s still: noise on five axes, the z gyro held at zero (suppressed), gravity on z;
/// with `tone`, a 10 Hz line of that size on every axis.
fn recording(tone: f64) -> (Vec<f64>, Vec<[f64; 6]>) {
    let seconds = 300.0;
    let n = (seconds * RATE) as usize;
    let line = sine(tone, 10.0, n, 0.3, RATE);
    let axes: Vec<Vec<f64>> = (0..6u64)
        .map(|k| {
            let noise = stream(0.003, 0.0005, seconds, RATE, k + 1);
            if k == 2 {
                vec![0.0; n]
            } else {
                add(&noise, &line)
            }
        })
        .collect();
    let t = (0..n).map(|i| 50.0 + i as f64 / RATE).collect();
    let rows = (0..n)
        .map(|i| {
            [
                axes[0][i],
                axes[1][i],
                axes[2][i],
                axes[3][i],
                axes[4][i],
                9.81 + axes[5][i],
            ]
        })
        .collect();
    (t, rows)
}

#[test]
fn a_quiet_recording_has_no_tone_and_its_fits_are_the_model() {
    let (t, rows) = recording(0.0);
    let a = analyse(&t, &rows, 200.0, None).expect("analyse");
    assert_eq!(a.quality.suppressed, vec!["gz"]);
    assert!(!a.curves.contains_key("gz"));
    assert_eq!(a.period, None);
    assert_eq!(a.intrinsic, a.fits);
    // Ten times one held value: every value new here, so 10 / 200 s.
    assert!((a.tau_min - 0.05).abs() < 1e-6, "{}", a.tau_min);
    let g = a.model.gyro.as_ref().expect("gyro");
    assert!((g.white / 0.003 - 1.0).abs() < 0.15, "{}", g.white);
    assert!((a.gravity.2 - 9.81).abs() < 0.05);
    let json = report::report_json(&a, "still.npz", "/sensors/imu/data_raw", "a test");
    let v: serde_json::Value = serde_json::from_str(&json).expect("valid JSON");
    for key in [
        "input",
        "topic",
        "tau_min",
        "quality",
        "fits",
        "tones",
        "tone_period",
        "intrinsic",
        "gravity",
        "model",
    ] {
        assert!(v.get(key).is_some(), "{key}");
    }
    assert!(v["intrinsic"].is_null() && v["tone_period"].is_null());
    assert_eq!(v["quality"]["suppressed"][0], "gz");
    assert!(v["fits"].get("gz").is_none());
    assert_eq!(v["model"]["source"], "a test");
    let yaml = report::model_text(&a, "still.npz", "a test");
    assert!(yaml.contains("  allan:\n") && !yaml.contains("operational"));
    assert!(yaml.contains("suppressed: [gz]"));
}

#[test]
fn a_steady_tone_gives_its_period_and_the_intrinsic_numbers() {
    let (t, rows) = recording(0.1);
    let a = analyse(&t, &rows, 200.0, None).expect("analyse");
    let p = a.period.expect("a tone");
    assert!((1.0 / p - 10.0).abs() < 1e-3, "{}", 1.0 / p);
    assert_eq!(a.strong.len(), 5);
    // Whole periods hide the tone: the white noise comes back near the stream's.
    let gx = &a.intrinsic["gx"];
    assert!((gx.white / 0.003 - 1.0).abs() < 0.2, "{}", gx.white);
    assert!(a.fits["gx"].white > gx.white);
    let v: serde_json::Value =
        serde_json::from_str(&report::report_json(&a, "x", "y", "z")).expect("valid JSON");
    assert!(v["intrinsic"]["gx"]["white"].is_number());
    let yaml = report::model_text(&a, "x", "z");
    assert!(yaml.contains("  intrinsic:") && yaml.contains("  operational:"));
    assert!(yaml.contains("    freq: 10.0000"));
    let svg = report::svg(&a, "a test & more");
    assert!(svg.starts_with("<svg") && svg.trim_end().ends_with("</svg>"));
    assert!(svg.contains("a test &amp; more"));
    for axis in ["gx", "gy", "ax", "ay", "az"] {
        assert!(svg.contains(&format!(">{axis}</text>")), "{axis}");
    }
    assert!(!svg.contains(">gz</text>"));
    assert!(svg.contains("<circle"), "the whole-period rings");
}
