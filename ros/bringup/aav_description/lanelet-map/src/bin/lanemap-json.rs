//! lanemap-json: the lane layer as JSON, for the Python tools (they keep no parser of
//! their own: the lane-map design, section 5).
//!
//! ```text
//! lanemap-json <tiles folder | lanemap.yaml> [--near X,Y,R] [--check] [--min-width W] [--radius R]
//! ```
//!
//! A tiles folder is loaded as every reader loads it (`chunks.yaml`'s `layers.lanemap`, every
//! file of `lanemap/`); a single `.yaml` file (an importer's, a test's) is read alone.
//! Prints `{"lines": [...], "lanes": [...], "stops": [...], "problems": [...], "load_s"}`:
//! each lane with its `centre` and `widths` ([left, right] m at each centre point), worked
//! out by `lanelet-map`. `--near X,Y,R`: only the lanes whose centre passes within R m of
//! (X, Y), their lines and stop lines. `--check`: one line, the validator's counts, and
//! each error; exit 1 on an error. `--min-width`, `--radius`: the car's width with its
//! margins and the planning turning radius, from `vehicle.yaml` (the caller's).

use std::collections::BTreeSet;
use std::path::Path;
use std::process::ExitCode;
use std::time::Instant;

use lanelet_map::validate::validate;
use lanelet_map::{Checks, LaneLayer};
use serde_json::{json, Value};

const USAGE: &str = "usage: lanemap-json <tiles folder | lanemap.yaml> [--near X,Y,R] [--check] \
                     [--min-width W] [--radius R]";

struct Args {
    path: String,
    near: Option<[f64; 3]>,
    check: bool,
    checks: Checks,
}

fn parse() -> Result<Args, String> {
    let mut args = std::env::args().skip(1);
    let (mut path, mut near, mut check, mut checks) = (None, None, false, Checks::default());
    while let Some(arg) = args.next() {
        let mut value = || args.next().ok_or_else(|| format!("{arg} needs a value"));
        match arg.as_str() {
            "--near" => {
                let text = value()?;
                let v: Vec<f64> = text
                    .split(',')
                    .map(|s| s.trim().parse())
                    .collect::<Result<_, _>>()
                    .map_err(|_| format!("--near {text}: X,Y,R in metres"))?;
                let [x, y, r] = v[..] else {
                    return Err(format!("--near {text}: three numbers"));
                };
                near = Some([x, y, r]);
            }
            "--check" => check = true,
            "--min-width" => {
                checks.min_width = value()?.parse().map_err(|_| "--min-width: metres")?;
            }
            "--radius" => {
                checks.turning_radius = value()?.parse().map_err(|_| "--radius: metres")?;
            }
            other if other.starts_with("--") => return Err(format!("unknown option {other}")),
            other => path = Some(other.to_string()),
        }
    }
    Ok(Args {
        path: path.ok_or("which tiles folder or lanemap.yaml?")?,
        near,
        check,
        checks,
    })
}

fn read(path: &Path) -> Result<LaneLayer, String> {
    if path.is_dir() {
        LaneLayer::load(path)
            .map(|(layer, _)| layer)
            .map_err(|e| e.to_string())
    } else {
        let text = std::fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))?;
        LaneLayer::from_yaml(&text, path).map_err(|e| e.to_string())
    }
}

fn run(args: &Args) -> Result<bool, String> {
    let started = Instant::now();
    let layer = read(Path::new(&args.path))?;
    let map = layer.map();
    let load_s = started.elapsed().as_secs_f64();
    let report = validate(&layer, &args.checks);
    if args.check {
        println!(
            "lanemap-json: {}: {} lines, {} lanes, {} stop lines; {}; read in {load_s:.2} s",
            args.path,
            layer.lines.len(),
            layer.lanes.len(),
            layer.stops.len(),
            report.summary()
        );
        for p in report.errors() {
            println!("  {p}");
        }
        return Ok(report.ok());
    }
    let wanted: BTreeSet<i64> = match args.near {
        Some([x, y, r]) => map.places_near(x, y, r).iter().map(|p| p.lanelet).collect(),
        None => layer.lanes.iter().map(|l| l.id).collect(),
    };
    let lanes: Vec<Value> = layer
        .lanes
        .iter()
        .filter(|l| wanted.contains(&l.id))
        .map(|l| {
            let lane = map.lanelet(l.id);
            let centre: Vec<[f64; 2]> = lane
                .map(|m| m.centre.iter().map(|p| [p.x, p.y]).collect())
                .unwrap_or_default();
            let mut walked = 0.0;
            let mut widths = Vec::new();
            for (i, p) in centre.iter().enumerate() {
                if i > 0 {
                    walked += (p[0] - centre[i - 1][0]).hypot(p[1] - centre[i - 1][1]);
                }
                widths.push(map.half_widths(l.id, walked).map(|(a, b)| [a, b]));
            }
            json!({
                "id": l.id, "left": l.left, "right": l.right, "reversed": l.reversed,
                "next": l.next, "left_lane": l.left_lane, "right_lane": l.right_lane,
                "opposite": l.opposite, "dead_end": l.dead_end, "speed": l.speed,
                "stop": l.stop, "gives_way_to": l.gives_way_to, "road": l.road,
                "kind": l.kind, "centre": centre, "widths": widths,
            })
        })
        .collect();
    let line_ids: BTreeSet<i64> = layer
        .lanes
        .iter()
        .filter(|l| wanted.contains(&l.id))
        .flat_map(|l| [l.left, l.right])
        .collect();
    let lines: Vec<Value> = layer
        .lines
        .iter()
        .filter(|l| line_ids.contains(&l.id))
        .map(|l| json!({"id": l.id, "paint": l.paint.word(), "points": l.points}))
        .collect();
    let stops: Vec<Value> = layer
        .stops
        .iter()
        .filter(|s| s.lanes.iter().any(|n| wanted.contains(n)))
        .map(|s| json!({"id": s.id, "lanes": s.lanes, "points": s.points}))
        .collect();
    let problems: Vec<Value> = report
        .problems
        .iter()
        .map(|p| {
            json!({"level": format!("{:?}", p.level).to_lowercase(), "rule": p.rule,
                        "ids": p.ids, "message": p.message})
        })
        .collect();
    let out = json!({"lines": lines, "lanes": lanes, "stops": stops, "problems": problems,
                     "load_s": load_s});
    println!("{out}");
    Ok(true)
}

fn main() -> ExitCode {
    match parse().and_then(|args| run(&args)) {
        Ok(true) => ExitCode::SUCCESS,
        Ok(false) => ExitCode::FAILURE,
        Err(why) => {
            eprintln!("lanemap-json: {why}\n{USAGE}");
            ExitCode::from(2)
        }
    }
}
