//! Recorded cubes played through grouping and the tracker, no ROS: which things moved.
//!
//! ```sh
//! cd ros/perception/aav_things
//! cargo run --release -p things-core --example replay -- CUBES.jsonl [--gap-alone] \
//!     [--show ID]... [--near X,Y]
//! ```
//!
//! Each line of `CUBES.jsonl`: `[stamp s, [x, y, yaw of base_link in odom], [[x, y, z], ...]]`,
//! the cubes in base_link (`/perception/voxels/cubes` and TF, recorded side by side). It
//! lists every confirmed thing moving 0.5 m/s or more in 3 clouds or more: on a course
//! where nothing moves, the perception score's "moving statics" (19 Dec, TODO 0.8 row 5a).
//! No background and no names: what the saved map would drop is listed too.
//!
//! | Option | Prints |
//! |---|---|
//! | `--gap-alone` | grouped by `gap` alone, as before 19 Dec (`GroupShape::graze` π/2) |
//! | `--show ID` | that thing at each cloud, and the groups within 4 m of it |
//! | `--near X,Y` | each cloud's groups and cubes within 3 m of (X, Y), odom |

use std::{collections::BTreeMap, error::Error, fs};

use serde_json::Value;
use things_core::{group, to_frame, Group, GroupShape, Pose2, Track, Tracker};

/// m/s: faster, a thing moves (the score's MOVING).
const MOVING: f64 = 0.5;
/// Clouds: a thing moving in this many counts (the score's FALSE_LEAST).
const LEAST: usize = 3;

/// What one thing did over the run.
#[derive(Default)]
struct Summary {
    first: f64,
    last: f64,
    sum_x: f64,
    sum_y: f64,
    looks: f64,
    highest: f64,
    longest: f64,
    sum_range: f64,
    moving: usize,
}

fn numbers(v: &Value) -> Vec<f64> {
    v.as_array()
        .map(|a| a.iter().map(|x| x.as_f64().unwrap_or(f64::NAN)).collect())
        .unwrap_or_default()
}

fn option<'a>(args: &'a [String], name: &str) -> impl Iterator<Item = &'a String> {
    let name = name.to_string();
    args.windows(2).filter(move |w| w[0] == name).map(|w| &w[1])
}

fn describe(g: &Group) -> String {
    format!(
        "[{:.2},{:.2} {:.2}x{:.2} h{:.2} n{}]",
        g.x, g.y, g.length, g.width, g.height, g.cubes
    )
}

fn show(stamp: f64, t: &Track, pose: Pose2, groups: &[Group]) {
    let near: Vec<String> = groups
        .iter()
        .filter(|g| (g.x - t.x[0]).hypot(g.y - t.x[1]) < 4.0)
        .map(describe)
        .collect();
    println!(
        "{stamp:.1} id {} at {:.2},{:.2} v {:.2},{:.2} {:.2}x{:.2} seen {}{} range {:.1} groups {}",
        t.id,
        t.x[0],
        t.x[1],
        t.x[2],
        t.x[3],
        t.length,
        t.width,
        t.seen,
        if t.coasting { " coasting" } else { "" },
        (t.x[0] - pose.x).hypot(t.x[1] - pose.y),
        near.join(" ")
    );
}

fn near(stamp: f64, at: [f64; 2], pose: Pose2, points: &[[f64; 3]], groups: &[Group]) {
    let (s, c) = pose.yaw.sin_cos();
    let mut cubes: Vec<String> = points
        .iter()
        .map(|p| {
            (
                pose.x + c * p[0] - s * p[1],
                pose.y + s * p[0] + c * p[1],
                p[2],
            )
        })
        .filter(|q| (q.0 - at[0]).hypot(q.1 - at[1]) < 3.0)
        .map(|q| format!("{:.2},{:.2},{:.2}", q.0, q.1, q.2))
        .collect();
    cubes.sort();
    let found: Vec<String> = groups
        .iter()
        .filter(|g| (g.x - at[0]).hypot(g.y - at[1]) < 3.0)
        .map(describe)
        .collect();
    println!(
        "{stamp:.1} car {:.2},{:.2} groups {} cubes {}",
        pose.x,
        pose.y,
        found.join(" "),
        cubes.join(" ")
    );
}

fn main() -> Result<(), Box<dyn Error>> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let file = args.first().ok_or("give a cubes .jsonl file")?;
    let shown: Vec<u32> = option(&args, "--show")
        .filter_map(|v| v.parse().ok())
        .collect();
    let at: Option<[f64; 2]> = option(&args, "--near")
        .next()
        .and_then(|v| v.split_once(','))
        .and_then(|(a, b)| Some([a.parse().ok()?, b.parse().ok()?]));
    let shape = if args.iter().any(|a| a == "--gap-alone") {
        GroupShape {
            graze: std::f64::consts::FRAC_PI_2,
            ..GroupShape::default()
        }
    } else {
        GroupShape::default()
    };
    let mut tracker = Tracker::default();
    let mut things: BTreeMap<u32, Summary> = BTreeMap::new();
    for line in fs::read_to_string(file)?
        .lines()
        .filter(|l| !l.trim().is_empty())
    {
        let v: Value = serde_json::from_str(line)?;
        let stamp = v[0].as_f64().ok_or("no stamp")?;
        let p = numbers(&v[1]);
        let pose = Pose2 {
            x: p[0],
            y: p[1],
            yaw: p[2],
        };
        let points: Vec<[f64; 3]> = v[2]
            .as_array()
            .ok_or("no cubes")?
            .iter()
            .map(|c| {
                let n = numbers(c);
                [n[0], n[1], n[2]]
            })
            .collect();
        let groups = to_frame(&group(&points, &shape), pose);
        tracker.step(stamp, &groups, [pose.x, pose.y]);
        if let Some(at) = at {
            near(stamp, at, pose, &points, &groups);
        }
        for t in tracker.at(stamp) {
            let s = things.entry(t.id).or_insert(Summary {
                first: stamp,
                ..Summary::default()
            });
            s.last = stamp;
            s.sum_x += t.x[0];
            s.sum_y += t.x[1];
            s.looks += 1.0;
            s.highest = s.highest.max(t.height);
            s.longest = s.longest.max(t.length.max(t.width));
            s.sum_range += (t.x[0] - pose.x).hypot(t.x[1] - pose.y);
            if t.x[2].hypot(t.x[3]) >= MOVING {
                s.moving += 1;
            }
            if shown.contains(&t.id) {
                show(stamp, &t, pose, &groups);
            }
        }
    }
    let moving: Vec<(&u32, &Summary)> = things.iter().filter(|(_, s)| s.moving >= LEAST).collect();
    for (id, s) in &moving {
        println!(
            "  id {id}: {:.1}-{:.1} s, at {:.2},{:.2} (odom), high {:.2}, long {:.2}, range {:.1}, \
             moving in {}",
            s.first,
            s.last,
            s.sum_x / s.looks,
            s.sum_y / s.looks,
            s.highest,
            s.longest,
            s.sum_range / s.looks,
            s.moving
        );
    }
    println!("moving statics: {}", moving.len());
    Ok(())
}
