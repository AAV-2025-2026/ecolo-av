//! lane_fix.py's answers (gen_vectors.py → vectors.json), and ours: the same reasons and
//! roads, the numbers the same to the bit on the computer that wrote them (within 1e-9
//! on another: libm's sin, cos and atan2 differ in the last bit between macOS and Linux).

use lane_fix::lanes::{LaneMap, Road};
use lane_fix::{across_covariance, seen_from, LanePose, Line, Lines, Pose, Seen, Settings};
use serde_json::Value;

fn f(v: &Value) -> f64 {
    v.as_f64().expect("a number")
}

fn same(a: f64, b: f64) -> bool {
    a.to_bits() == b.to_bits()
        || (a.is_nan() && b.is_nan())
        || (a - b).abs() <= 1e-9 * a.abs().max(b.abs()).max(1.0)
}

fn vectors() -> Value {
    serde_json::from_str(include_str!("vectors.json")).expect("vectors.json")
}

fn line(v: &Value) -> Option<Line> {
    v.as_object().map(|_| Line {
        a: f(&v["a"]),
        b: f(&v["b"]),
        c: f(&v["c"]),
    })
}

fn seen(v: &Value) -> Option<Seen> {
    v.as_object().map(|_| Seen {
        offset: f(&v["offset"]),
        heading: f(&v["heading"]),
        width: f(&v["width"]),
        lines: match v["lines"].as_i64() {
            Some(2) => Lines::Both,
            Some(1) => Lines::One,
            other => panic!("lines {other:?}"),
        },
        confidence: f(&v["confidence"]),
        curvature: f(&v["curvature"]),
    })
}

fn map(v: &Value) -> LaneMap {
    let roads = v
        .as_array()
        .expect("roads")
        .iter()
        .map(|r| Road {
            name: r["name"].as_str().expect("name").to_string(),
            points: r["points"]
                .as_array()
                .expect("points")
                .iter()
                .map(|p| (f(&p[0]), f(&p[1])))
                .collect(),
            width: f(&r["width"]),
            lanes: r["lanes"].as_i64().expect("lanes"),
            oneway: r["oneway"].as_bool().expect("oneway"),
            edge_inset: f(&r["edge_inset"]),
        })
        .collect();
    LaneMap::new(roads)
}

fn settings(v: &Value) -> Settings {
    Settings {
        min_confidence: f(&v["min_confidence"]),
        max_heading: f(&v["max_heading"]),
        max_heading_gap: f(&v["max_heading_gap"]),
        max_bend_gap: f(&v["max_bend_gap"]),
        width_tolerance: f(&v["width_tolerance"]),
        max_jump: f(&v["max_jump"]),
        jump_window: f(&v["jump_window"]),
        max_innovation: f(&v["max_innovation"]),
        behind: f(&v["behind"]),
        ahead: f(&v["ahead"]),
        step: f(&v["step"]),
        sigma_both: f(&v["sigma_both"]),
        sigma_one: f(&v["sigma_one"]),
        sigma_along: f(&v["sigma_along"]),
        sigma_yaw: f(&v["sigma_yaw"]),
    }
}

#[test]
fn the_default_settings_are_the_pythons() {
    let v = vectors();
    assert_eq!(settings(&v["settings"][0]), Settings::default());
}

#[test]
fn the_lines_give_the_same_offset() {
    let v = vectors();
    let cases = v["lines"].as_array().expect("lines");
    for (i, c) in cases.iter().enumerate() {
        let (left, right) = (line(&c["left"]), line(&c["right"]));
        let got = seen_from(
            left.as_ref(),
            right.as_ref(),
            f(&c["width"]),
            f(&c["lc"]),
            f(&c["rc"]),
        );
        match (got, seen(&c["seen"])) {
            (None, None) => {}
            (Some(g), Some(w)) => assert!(
                g.lines == w.lines
                    && same(g.offset, w.offset)
                    && same(g.heading, w.heading)
                    && same(g.width, w.width)
                    && same(g.confidence, w.confidence)
                    && same(g.curvature, w.curvature),
                "case {i}: {g:?} against {w:?}"
            ),
            (g, w) => panic!("case {i}: {g:?} against {w:?}"),
        }
    }
    assert!(cases.len() > 1000);
}

#[test]
fn the_same_covariance() {
    let v = vectors();
    for (i, c) in v["covariances"]
        .as_array()
        .expect("cases")
        .iter()
        .enumerate()
    {
        let a = &c["args"];
        let got = across_covariance(f(&a[0]), f(&a[1]), f(&a[2]), f(&a[3]));
        let want = c["cov"].as_array().expect("cov");
        assert!(
            got.iter().zip(want).all(|(g, w)| same(*g, f(w))),
            "case {i}"
        );
    }
}

#[test]
fn the_same_roads_at_each_point() {
    let v = vectors();
    let maps = &v["maps"];
    for (i, c) in v["roads_at"].as_array().expect("cases").iter().enumerate() {
        let lanes = map(&maps[c["map"].as_str().expect("map")]);
        let got: Vec<&str> = lanes
            .roads_at(f(&c["x"]), f(&c["y"]))
            .iter()
            .map(|r| r.name.as_str())
            .collect();
        let want: Vec<&str> = c["roads"]
            .as_array()
            .expect("roads")
            .iter()
            .map(|r| r.as_str().expect("name"))
            .collect();
        assert_eq!(got, want, "case {i}");
    }
}

#[test]
fn every_run_the_same_fix_or_reason() {
    let v = vectors();
    let maps = &v["maps"];
    let mut fixes = 0;
    for (ri, run) in v["runs"].as_array().expect("runs").iter().enumerate() {
        let s = settings(&v["settings"][run["settings"].as_u64().expect("index") as usize]);
        let mut gates = LanePose::new(map(&maps[run["map"].as_str().expect("map")]), s);
        for (si, step) in run["steps"].as_array().expect("steps").iter().enumerate() {
            let p = &step["pose"];
            let pose = Pose {
                x: f(&p[0]),
                y: f(&p[1]),
                yaw: f(&p[2]),
            };
            let got = gates.update(f(&step["t"]), pose, seen(&step["seen"]).as_ref());
            let why = step["why"].as_str().expect("why");
            match got {
                Err(r) => assert_eq!(r.as_str(), why, "run {ri} step {si}"),
                Ok(fix) => {
                    assert_eq!(why, "ok", "run {ri} step {si}");
                    let w = &step["fix"];
                    let cov = w["covariance"].as_array().expect("covariance");
                    assert!(
                        same(fix.x, f(&w["x"]))
                            && same(fix.y, f(&w["y"]))
                            && same(fix.yaw, f(&w["yaw"]))
                            && same(fix.offset, f(&w["offset"]))
                            && fix.road == w["road"].as_str().expect("road")
                            && fix.covariance.iter().zip(cov).all(|(g, c)| same(*g, f(c))),
                        "run {ri} step {si}: {fix:?} against {w}"
                    );
                    fixes += 1;
                }
            }
        }
        assert_eq!(gates.summary(), run["summary"].as_str().expect("summary"));
        assert_eq!(gates.summary(), run["again"].as_str().expect("again"));
    }
    assert!(fixes > 500, "{fixes} fixes");
}
