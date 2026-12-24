//! Lining up before the cut (the design's step 2, "Done when"): a 1 m move found and
//! applied, a 3 m move refused with nothing written, and with nothing joined round the
//! area the match onto the guess recorded, not applied.
//!
//! ```text
//!  y                                       the lot: x 100-120, y 20-40 (footprint 88-132)
//!  60 ┌───────────────────────────────┐   an earlier join, B: x 140-170, y 10-50; its
//!     │  walls ╱  │ lot │   ─── B ──  │   footprint reaches x 128: the lot's 30 m ring
//!     │   │       └─────┘  │  ╲  ▪    │   east of x 132 is joined
//!   0 └───────────────────────────────┘   the drives' map: the true walls, moved by GPS
//!     60                            200 x
//! ```

use std::fs;
use std::path::{Path, PathBuf};

use map_chunks::Point;
use map_tiles::join::lineup::MOST_FIT_M;
use map_tiles::join::{join, AreaMap, Footprint, Join, JoinError, LinedUp};
use map_tiles::{Layer, Manifest};

type P3 = ndt_core::Point;

fn scratch(name: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!("map-tiles-lineup-{name}-{}", std::process::id()));
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).expect("a scratch folder");
    dir
}

/// The true world: walls of several headings and some posts, 0.2 m apart, 0.4 to 2.4 m up.
fn world() -> Vec<P3> {
    let walls: [((f64, f64), (f64, f64)); 11] = [
        ((135.0, 15.0), (135.0, 45.0)),
        ((140.0, 20.0), (158.0, 20.0)),
        ((145.0, 30.0), (155.0, 42.0)),
        ((150.0, 52.0), (161.0, 44.0)),
        ((138.0, 58.0), (152.0, 61.0)),
        ((70.0, 10.0), (70.0, 50.0)),
        ((75.0, 55.0), (95.0, 62.0)),
        ((80.0, 0.0), (120.0, -5.0)),
        ((60.0, 66.0), (85.0, 66.0)),
        ((104.0, 26.0), (114.0, 26.0)),
        ((110.0, 30.0), (110.0, 36.0)),
    ];
    let posts = [(142.0, 38.0), (157.0, 28.0), (78.0, 35.0), (125.0, 60.0)];
    let mut points = Vec::new();
    for ((ax, ay), (bx, by)) in walls {
        let n = ((bx - ax).hypot(by - ay) / 0.2).ceil() as usize;
        for k in 0..=n {
            let t = k as f64 / n as f64;
            for h in 0..6 {
                points.push(P3::new(
                    ax + t * (bx - ax),
                    ay + t * (by - ay),
                    0.4 + 0.4 * f64::from(h),
                ));
            }
        }
    }
    for (x, y) in posts {
        for a in 0..8 {
            let turn = f64::from(a) * std::f64::consts::FRAC_PI_4;
            for h in 0..6 {
                points.push(P3::new(
                    x + 0.3 * turn.cos(),
                    y + 0.3 * turn.sin(),
                    0.4 + 0.4 * f64::from(h),
                ));
            }
        }
    }
    points
}

/// Tiles holding the world's points, with an earlier join B or none.
fn tiles(dir: &Path, joined_b: bool) {
    let grid = map_chunks::Grid::new(Point::new(0.0, 0.0), 64.0).expect("a grid");
    let mut chunks = ndt_core::chunks::split(&world(), &grid);
    for (key, points) in &mut chunks {
        let path = Layer::Ndt.path(dir, *key);
        fs::create_dir_all(path.parent().expect("a folder")).expect("its folder");
        let mut bytes = Vec::new();
        ndt_core::pcd::write(&mut bytes, points).expect("written");
        fs::write(path, bytes).expect("written");
    }
    let joined = if joined_b {
        "joined:\n- area: lot:B\n  drives: [old]\n  \
         footprint: {ring: [[140, 10], [170, 10], [170, 50], [140, 50]], widen_m: 12.0}\n  \
         lined_up: gps\n  moved: {x_m: 0, y_m: 0, yaw_deg: 0, about: [155, 30]}\n  \
         baked: 2026-12-20T10:00Z\n  from: chunks\n"
    } else {
        ""
    };
    fs::write(
        dir.join("chunks.yaml"),
        format!(
            "version: 3\norigin: [0.0, 0.0]\nsize: 64.0\nlayers: {{ndt: {}}}\n{joined}",
            chunks.len()
        ),
    )
    .expect("written");
}

/// The drives' map of the lot: the world within 60 m, slid by the GPS's error.
fn area(dir: &Path, error: (f64, f64)) {
    fs::create_dir_all(dir).expect("a folder");
    let points: Vec<P3> = world()
        .into_iter()
        .filter(|p| (p.x - 110.0).hypot(p.y - 30.0) < 60.0)
        .map(|p| P3::new(p.x + error.0, p.y + error.1, p.z))
        .collect();
    let mut bytes = Vec::new();
    ndt_core::pcd::write(&mut bytes, &points).expect("written");
    fs::write(dir.join("ndt.pcd"), bytes).expect("written");
    let mut pgm = b"P5\n4 4\n255\n".to_vec();
    pgm.extend([128u8; 16]);
    fs::write(dir.join("map2d.pgm"), pgm).expect("written");
    fs::write(
        dir.join("map2d.yaml"),
        "image: map2d.pgm\nresolution: 0.25\norigin: [0.0, 0.0, 0.0]\n\
         occupied_thresh: 0.65\nfree_thresh: 0.25\n",
    )
    .expect("written");
}

fn lot() -> (String, Footprint) {
    Footprint::read_area("area: lot:P4\nring: [[100, 20], [120, 20], [120, 40], [100, 40]]\n")
        .expect("a footprint")
}

fn run(name: &str, joined_b: bool, error: (f64, f64)) -> (PathBuf, PathBuf, Result<(), JoinError>) {
    let root = scratch(name);
    let source = root.join("chunks");
    tiles(&source, joined_b);
    area(&root.join("lot"), error);
    let map = AreaMap::read(&root.join("lot")).expect("reads");
    let (id, footprint) = lot();
    let out = root.join("chunks-1");
    let made = join(&Join {
        source: &source,
        out: &out,
        area: &id,
        footprint: &footprint,
        map: &map,
        baked: "2026-12-21T15:02Z".into(),
    })
    .map(|_| ());
    (root, out, made)
}

#[test]
fn a_1_m_move_is_found_and_applied() {
    let (root, out, made) = run("found", true, (0.8, -0.6));
    made.expect("joins");
    let manifest = Manifest::read(&out).expect("reads");
    let record = manifest.joined.last().expect("a record");
    assert_eq!(record.lined_up, LinedUp::JoinedAreas);
    let m = record.moved;
    assert!(
        (m.x_m + 0.8).abs() < 0.1 && (m.y_m - 0.6).abs() < 0.1 && m.yaw_deg.abs() < 0.3,
        "{m:?}"
    );
    let fit = record.fit_m.expect("a fit");
    assert!(fit < MOST_FIT_M, "{fit}");
    assert!(record.on_guess.is_none());
    // Applied: the wall at y = 26 inside the lot is back near 26, not 25.4.
    let grid = map_chunks::Grid::new(Point::new(0.0, 0.0), 64.0).expect("a grid");
    let key = grid.key_at(Point::new(108.0, 26.0));
    let points = ndt_core::pcd::read(fs::File::open(Layer::Ndt.path(&out, key)).expect("there"))
        .expect("a pcd");
    let wall: Vec<&P3> = points
        .iter()
        .filter(|p| (104.5..113.5).contains(&p.x) && (24.5..27.5).contains(&p.y))
        .collect();
    assert!(!wall.is_empty());
    let mean_y = wall.iter().map(|p| p.y).sum::<f64>() / wall.len() as f64;
    assert!((mean_y - 26.0).abs() < 0.1, "{mean_y}");
    let _ = fs::remove_dir_all(root);
}

#[test]
fn a_3_m_move_is_refused_and_nothing_written() {
    let (root, out, made) = run("refused", true, (3.0, 0.0));
    let err = made.expect_err("refused");
    let JoinError::Refused(why) = &err else {
        panic!("{err}");
    };
    assert!(why.contains("over 2 m"), "the move gate refuses it: {why}");
    assert!(!out.exists(), "nothing written");
    assert!(!root.join(".chunks-1.part").exists());
    let _ = fs::remove_dir_all(root);
}

#[test]
fn with_nothing_joined_round_it_the_match_is_recorded_not_applied() {
    let (root, out, made) = run("gps", false, (0.8, -0.6));
    made.expect("joins");
    let manifest = Manifest::read(&out).expect("reads");
    let record = manifest.joined.last().expect("a record");
    assert_eq!(record.lined_up, LinedUp::Gps);
    assert_eq!(
        (record.moved.x_m, record.moved.y_m, record.moved.yaw_deg),
        (0.0, 0.0, 0.0)
    );
    assert!(record.fit_m.is_none());
    let on_guess = record.on_guess.expect("the match onto the guess, recorded");
    assert!(
        (on_guess.moved.x_m + 0.8).abs() < 0.1 && (on_guess.moved.y_m - 0.6).abs() < 0.1,
        "{on_guess:?}"
    );
    // Not applied: the wall at y = 26 is where GPS put it, 25.4.
    let grid = map_chunks::Grid::new(Point::new(0.0, 0.0), 64.0).expect("a grid");
    let key = grid.key_at(Point::new(108.0, 26.0));
    let points = ndt_core::pcd::read(fs::File::open(Layer::Ndt.path(&out, key)).expect("there"))
        .expect("a pcd");
    let moved_wall = points
        .iter()
        .filter(|p| (105.5..112.5).contains(&p.x) && (25.2..25.6).contains(&p.y))
        .count();
    assert!(moved_wall > 0, "the drives' wall, unmoved, at y 25.4");
    let _ = fs::remove_dir_all(root);
}
