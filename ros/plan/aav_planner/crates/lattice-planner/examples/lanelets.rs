//! The route level on the campus, the lane layer against `lanes.yaml` (Ben, 1 Dec: "lanelet2 can
//! we optimize, why is it slower"; Lanelet2's `.osm` until the lane layer plan's step 10,
//! 18 Dec), no ROS. For each leg of the campus and University Drive
//! tours (`tools/controller_compare.py`'s TOURS):
//!
//! - the first plan: the lane line's length on each map and how the planner makes the path;
//! - a drive: plan, go [`REPLAN_EVERY`] m along the plan, plan again from there (as the
//!   navigator replans while the car drives). The metres driven, each plan's way (`L` lane,
//!   else the lattice and why: `o` off the map, `s` short, `d` a detour), the degrees the
//!   driven path turns, the metres of it tighter than the car turns, its kinks (a step
//!   turning more than [`KINK`]), the stop lines passed; and the lane line alone (the map's
//!   own part, before any lattice): from the first pose of the drive on the lanes to the
//!   goal, its metres, the metres tighter than the car, its kinks. With `--spots`, where
//!   each tight stretch of the lane layer's drive is (x, y, m, its tightest radius; 2 Dec,
//!   the joins).
//! - with `--curves` (the lane layer's gate 2, 19 Dec): each leg's first lane line and first
//!   plan on both maps, side by side: the points' spacing, the curvature over a 1 m and a
//!   4 m window (RMS and worst, 1/m), how fast it changes (RMS, 1/m²), and how far the lane
//!   layer's line lies from `lanes.yaml`'s (median, 90 %, worst; where both run).
//!   `--dump=DIR`: each line and plan into DIR as JSON (`[[x, y, yaw], ...]`); without
//!   `--curves`, each drive's poses (20 Dec: the sway, turn by turn).
//!
//! ```sh
//! cargo run --release -p lattice-planner --example lanelets -- \
//!   maps/campus/chunks-1 maps/campus/lanes.yaml [--spots] [--curves]
//! ```

use costmap::Grid;
use lattice_planner::curves::wrap;
use lattice_planner::lane::{roads_from_json, How, LaneRouter, LaneSettings};
use lattice_planner::{length, scenes, Planner, Pose};
use std::path::Path;

/// (name, x, y, heading degrees): the legs, each from the last goal (the first and the
/// fourth from P4).
const LEGS: [(&str, f64, f64, f64); 6] = [
    ("campus: out of the lot", 73.0, -38.0, 45.0),
    ("campus: along the road", 165.0, -111.0, -40.0),
    ("campus: round the bend", 139.0, -190.0, 109.0),
    ("university: onto University Drive", 87.7, -72.6, -67.4),
    ("university: down University Drive", 139.9, -196.4, -67.0),
    ("university: round the bend south", 169.0, -337.4, -129.0),
];

/// m between the replans of a drive.
const REPLAN_EVERY: f64 = 10.0;
/// rad: one step of the path turning more than this is a kink (the lane line's points are
/// 0.25 m apart: at the car's radius a step turns 4 degrees).
const KINK: f64 = 12.0 * std::f64::consts::PI / 180.0;
/// m: a stop line this near the driven path is passed.
const STOP_NEAR: f64 = 1.5;

/// Each leg's start and goal.
fn legs() -> Vec<(&'static str, Pose, Pose)> {
    let mut from = scenes::CAMPUS_START;
    LEGS.iter()
        .enumerate()
        .map(|(i, &(name, x, y, deg))| {
            if i == 3 {
                from = scenes::CAMPUS_START;
            }
            let goal = Pose::new(x, y, deg.to_radians());
            let leg = (name, from, goal);
            from = goal;
            leg
        })
        .collect()
}

/// How a plan was made, as a word, and as one letter.
fn how(h: &How) -> (String, char) {
    match h {
        How::Lane(m) => (format!("lane {m:.0}"), 'L'),
        How::Pass(m, _) => (format!("pass {m:.0}"), 'L'),
        How::Lattice(why) => (
            format!("lattice ({})", why.word()),
            why.word().chars().next().unwrap_or('?'),
        ),
    }
}

/// How a line bends: its metres, those tighter than the car, its kinks, and where.
#[derive(Default)]
struct Bends {
    metres: f64,
    tight: f64,
    kinks: usize,
    /// Each tight stretch: where it starts (x, y), its metres, its tightest radius.
    spots: Vec<(f64, f64, f64, f64)>,
}

impl Bends {
    /// Count one step from `a` to `b`, `sharpest` (1/m) the most the car turns; return how
    /// far it turns (rad).
    fn step(&mut self, a: &Pose, b: &Pose, sharpest: f64) -> f64 {
        let ds = (b.x - a.x).hypot(b.y - a.y);
        let turn = wrap(b.yaw - a.yaw).abs();
        self.metres += ds;
        self.kinks += usize::from(turn > KINK);
        if ds > 1e-6 && turn / ds > sharpest {
            self.tight += ds;
            match self.spots.last_mut() {
                Some(s) if (s.0 - a.x).hypot(s.1 - a.y) < s.2 + 2.0 * ds => {
                    s.2 += ds;
                    s.3 = s.3.min(ds / turn);
                }
                _ => self.spots.push((a.x, a.y, ds, ds / turn)),
            }
        }
        turn
    }

    /// A whole line's.
    fn of(line: &[Pose], sharpest: f64) -> Self {
        let mut b = Self::default();
        for w in line.windows(2) {
            b.step(&w[0], &w[1], sharpest);
        }
        b
    }
}

/// What a drive came to.
#[derive(Default)]
struct Drive {
    path: Bends,
    plans: String,
    turned: f64,
    /// The lane line from the drive's first pose on the lanes.
    line: Option<Bends>,
    stops: Vec<(f64, f64)>,
    /// The poses driven, each plan's first [`REPLAN_EVERY`] m in turn (`--dump`).
    driven: Vec<Pose>,
}

/// Drive from `start` to `goal`, replanning every [`REPLAN_EVERY`] m.
fn drive(router: &LaneRouter, planner: &Planner, grid: &Grid, start: &Pose, goal: &Pose) -> Drive {
    let mut d = Drive::default();
    let mut here = *start;
    let sharpest = 1.02 / planner.turning_radius();
    for _ in 0..400 {
        if d.line.is_none() {
            d.line = router
                .lane_line(&here, goal, planner.turning_radius())
                .map(|l| Bends::of(&l, sharpest));
        }
        let Ok(p) = router.plan(planner, grid, &here, goal, &|| false) else {
            d.plans.push('!');
            break;
        };
        d.plans.push(how(&p.how).1);
        let walked_before = d.path.metres;
        let mut next = p.plan.poses.last().copied().unwrap_or(here);
        for w in p.plan.poses.windows(2) {
            d.turned += d.path.step(&w[0], &w[1], sharpest);
            d.driven.push(w[1]);
            for &(sx, sy) in &p.stops {
                let near = (w[1].x - sx).hypot(w[1].y - sy) < STOP_NEAR;
                if near && !d.stops.iter().any(|q| (q.0 - sx).hypot(q.1 - sy) < 3.0) {
                    d.stops.push((sx, sy));
                }
            }
            if d.path.metres - walked_before >= REPLAN_EVERY {
                next = w[1];
                break;
            }
        }
        here = next;
        if (here.x - goal.x).hypot(here.y - goal.y) < 1.0 {
            break;
        }
    }
    d
}

/// A line's shape: point spacing (m, mean and worst), the curvature over a 1 m and a 4 m
/// window (RMS, worst; 1/m), and its change along the line over 1 m (RMS, 1/m²).
#[derive(Debug, Default)]
struct Shape {
    metres: f64,
    spacing: (f64, f64),
    k1: (f64, f64),
    k4: (f64, f64),
    dk: f64,
}

/// Each pose's arc length along `line`.
fn along(line: &[Pose]) -> Vec<f64> {
    let mut s = vec![0.0];
    for w in line.windows(2) {
        let last = s.last().copied().unwrap_or(0.0);
        s.push(last + (w[1].x - w[0].x).hypot(w[1].y - w[0].y));
    }
    s
}

/// The curvature at each pose over a `window` m centred on it (1/m): the heading turned
/// across the window over its length; None where the window runs off either end.
fn curvature(line: &[Pose], s: &[f64], window: f64) -> Vec<Option<f64>> {
    let half = 0.5 * window;
    // The heading by the points themselves (the poses' yaw agrees, but a resampled line's
    // last pose may not).
    let heading: Vec<f64> = line
        .windows(2)
        .map(|w| (w[1].y - w[0].y).atan2(w[1].x - w[0].x))
        .collect();
    // The total turn from the start up to each segment, unwrapped.
    let mut turned = vec![0.0];
    for w in heading.windows(2) {
        let last = turned.last().copied().unwrap_or(0.0);
        turned.push(last + wrap(w[1] - w[0]));
    }
    (0..line.len())
        .map(|i| {
            let (lo, hi) = (s[i] - half, s[i] + half);
            if lo < 0.0 || hi > *s.last()? || heading.is_empty() {
                return None;
            }
            let a = s.partition_point(|&x| x < lo).min(heading.len() - 1);
            let b = s
                .partition_point(|&x| x < hi)
                .saturating_sub(1)
                .min(heading.len() - 1);
            let length = s[b + 1] - s[a];
            (b > a && length > 1e-6).then(|| (turned[b] - turned[a]) / length)
        })
        .collect()
}

fn rms_worst(values: &[f64]) -> (f64, f64) {
    if values.is_empty() {
        return (f64::NAN, f64::NAN);
    }
    let rms = (values.iter().map(|v| v * v).sum::<f64>() / values.len() as f64).sqrt();
    (rms, values.iter().fold(0.0_f64, |m, v| m.max(v.abs())))
}

impl Shape {
    fn of(line: &[Pose]) -> Self {
        let s = along(line);
        let steps: Vec<f64> = s.windows(2).map(|w| w[1] - w[0]).collect();
        let spacing = (
            steps.iter().sum::<f64>() / steps.len().max(1) as f64,
            steps.iter().fold(0.0_f64, |m, &v| m.max(v)),
        );
        let k1: Vec<f64> = curvature(line, &s, 1.0).into_iter().flatten().collect();
        let k4: Vec<f64> = curvature(line, &s, 4.0).into_iter().flatten().collect();
        // The change over 1 m: each 1 m window's curvature against the next one's.
        let k1_at: Vec<(f64, f64)> = curvature(line, &s, 1.0)
            .into_iter()
            .zip(&s)
            .filter_map(|(k, &x)| Some((x, k?)))
            .collect();
        let dk: Vec<f64> = k1_at
            .iter()
            .filter_map(|&(x, k)| {
                let j = k1_at.partition_point(|&(y, _)| y < x + 1.0);
                let &(y, k2) = k1_at.get(j)?;
                (y - x > 1e-6).then(|| (k2 - k) / (y - x))
            })
            .collect();
        Self {
            metres: s.last().copied().unwrap_or(0.0),
            spacing,
            k1: rms_worst(&k1),
            k4: rms_worst(&k4),
            dk: rms_worst(&dk).0,
        }
    }

    fn line(&self) -> String {
        format!(
            "{:5.0} m, a point every {:.2} m (worst {:.2}), curvature 1 m {:.3} / {:.2}, \
             4 m {:.3} / {:.2}, change {:.3}",
            self.metres,
            self.spacing.0,
            self.spacing.1,
            self.k1.0,
            self.k1.1,
            self.k4.0,
            self.k4.1,
            self.dk
        )
    }
}

/// m from each pose of `a` to the polyline `b`, where the foot falls inside `b` (not off
/// either end): sorted.
fn gaps(a: &[Pose], b: &[Pose]) -> Vec<f64> {
    let mut out: Vec<f64> = a
        .iter()
        .filter_map(|p| {
            b.windows(2)
                .filter_map(|w| {
                    let (dx, dy) = (w[1].x - w[0].x, w[1].y - w[0].y);
                    let l2 = dx * dx + dy * dy;
                    if l2 < 1e-12 {
                        return None;
                    }
                    let t = ((p.x - w[0].x) * dx + (p.y - w[0].y) * dy) / l2;
                    (0.0..=1.0)
                        .contains(&t)
                        .then(|| (p.x - w[0].x - t * dx).hypot(p.y - w[0].y - t * dy))
                })
                .min_by(f64::total_cmp)
        })
        .collect();
    out.sort_by(f64::total_cmp);
    out
}

/// The value `q` of the way up sorted `values`.
fn quantile(values: &[f64], q: f64) -> f64 {
    if values.is_empty() {
        return f64::NAN;
    }
    values[((values.len() - 1) as f64 * q).round() as usize]
}

/// The lane layer's gate 2: each leg's first lane line and plan on both maps.
fn curves(
    lanes: &LaneRouter,
    layer: &LaneRouter,
    planner: &Planner,
    grid: &Grid,
    dump: Option<&Path>,
) {
    let radius = planner.turning_radius();
    println!(
        "The lines, each leg's first: m, spacing (m), curvature over 1 m and 4 m (RMS / worst, \
         1/m), its change (RMS, 1/m^2); the lane layer's line from lanes.yaml's (m)"
    );
    for (name, from, goal) in legs() {
        println!("{name}");
        let lines = [lanes, layer].map(|r| r.lane_line(&from, &goal, radius));
        let plans = [lanes, layer].map(|r| {
            r.plan(planner, grid, &from, &goal, &|| false)
                .ok()
                .map(|p| p.plan.poses)
        });
        if let Some(dir) = dump {
            for (what, pair) in [("line", &lines), ("plan", &plans)] {
                for (map, l) in ["lanes_yaml", "lanemap"].iter().zip(pair) {
                    let xy: Vec<[f64; 3]> = l.iter().flatten().map(|p| [p.x, p.y, p.yaw]).collect();
                    let file = dir.join(format!(
                        "{}-{what}-{map}.json",
                        name.replace([' ', ':'], "_")
                    ));
                    if let Err(e) = std::fs::write(&file, serde_json::json!(xy).to_string()) {
                        eprintln!("{}: {e}", file.display());
                    }
                }
            }
        }
        for (what, pair) in [("line", &lines), ("plan", &plans)] {
            for (map, l) in ["lanes.yaml", "lane layer"].iter().zip(pair) {
                match l {
                    Some(l) if l.len() > 2 => {
                        println!("  {what} {map:10} {}", Shape::of(l).line());
                    }
                    _ => println!("  {what} {map:10} -"),
                }
            }
            if let [Some(a), Some(b)] = pair {
                let g = gaps(b, a);
                println!(
                    "  {what} apart: median {:.2} m, 90 % {:.2} m, worst {:.2} m ({} points)",
                    quantile(&g, 0.5),
                    quantile(&g, 0.9),
                    g.last().copied().unwrap_or(f64::NAN),
                    g.len()
                );
            }
        }
    }
}

fn main() -> Result<(), String> {
    let (flags, files): (Vec<String>, Vec<String>) =
        std::env::args().skip(1).partition(|a| a.starts_with("--"));
    let spots = flags.iter().any(|f| f == "--spots");
    let [tiles, lanes] = files.as_slice() else {
        return Err("usage: lanelets <tiles folder> <lanes.yaml> [--spots] [--curves]".into());
    };
    let read = |p: &str| std::fs::read_to_string(p).map_err(|e| format!("{p}: {e}"));
    let lanelets = LaneRouter::from_lanemap(Path::new(tiles), LaneSettings::default())
        .map_err(|e| format!("{tiles}: {e}"))?;
    let yaml: serde_json::Value =
        serde_saphyr::from_str(&read(lanes)?).map_err(|e| e.to_string())?;
    let roads = LaneRouter::new(roads_from_json(&yaml)?, LaneSettings::default());
    let grid = scenes::campus_area((-60.0, -420.0), (260.0, 60.0))?;
    let planner = scenes::planner(true);
    let radius = planner.turning_radius();
    let dump = flags
        .iter()
        .find_map(|f| f.strip_prefix("--dump="))
        .map(Path::new);
    if flags.iter().any(|f| f == "--curves") {
        curves(&roads, &lanelets, &planner, &grid, dump);
        return Ok(());
    }
    let line = |r: &LaneRouter, from: &Pose, goal: &Pose| {
        r.lane_line(from, goal, radius).map_or("-".into(), |l| {
            let turned: f64 = l.windows(2).map(|w| wrap(w[1].yaw - w[0].yaw).abs()).sum();
            format!("{:.0} m {:.0} deg", length(&l), turned.to_degrees())
        })
    };
    let first = |r: &LaneRouter, from: &Pose, goal: &Pose| {
        r.plan(&planner, &grid, from, goal, &|| false)
            .map_or_else(|e| format!("no path: {e}"), |p| how(&p.how).0)
    };
    println!("The first plan: the lane line (m, degrees turned), and the path");
    println!(
        "{:34} {:>16} {:>16}  {:18} {:18}",
        "leg", "lanes.yaml", "lane layer", "lanes.yaml", "lane layer"
    );
    for (name, from, goal) in legs() {
        println!(
            "{name:34} {:>16} {:>16}  {:18} {:18}",
            line(&roads, &from, &goal),
            line(&lanelets, &from, &goal),
            first(&roads, &from, &goal),
            first(&lanelets, &from, &goal)
        );
    }
    println!();
    println!(
        "A drive, replanned every {REPLAN_EVERY} m: m driven, degrees turned, m tighter than \
         the car, kinks, stop lines, the plans"
    );
    for (name, from, goal) in legs() {
        for (map, router) in [("lanes.yaml", &roads), ("lane layer", &lanelets)] {
            let d = drive(router, &planner, &grid, &from, &goal);
            if let Some(dir) = dump {
                let xy: Vec<[f64; 3]> = d.driven.iter().map(|p| [p.x, p.y, p.yaw]).collect();
                let file = dir.join(format!(
                    "{}-drive-{}.json",
                    name.replace([' ', ':'], "_"),
                    map.replace([' ', '.'], "_")
                ));
                if let Err(e) = std::fs::write(&file, serde_json::json!(xy).to_string()) {
                    eprintln!("{}: {e}", file.display());
                }
            }
            println!(
                "{name:34} {map:10} {:5.0} m {:5.0} deg {:4.1} m {:3} kinks {} stops  {}",
                d.path.metres,
                d.turned.to_degrees(),
                d.path.tight,
                d.path.kinks,
                d.stops.len(),
                d.plans
            );
            let none = Bends::default();
            let line = d.line.as_ref().unwrap_or(&none);
            println!(
                "{:34} {:10} {:5.0} m of lane line, {:4.1} m tighter, {} kinks",
                "", "", line.metres, line.tight, line.kinks
            );
            if spots && map == "lane layer" {
                for (what, b) in [("path", &d.path), ("line", line)] {
                    for (x, y, m, r) in &b.spots {
                        println!(
                            "{:34}   {what} tight at ({x:6.1}, {y:6.1}): {m:4.1} m, radius {r:4.2} m",
                            ""
                        );
                    }
                }
            }
        }
    }
    Ok(())
}
