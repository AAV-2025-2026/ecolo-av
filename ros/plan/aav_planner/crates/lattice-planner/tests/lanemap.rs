//! The lane-centre planner on the lane layer (`lane_graph:=lanemap`, the lane layer plan's
//! step 3, a challenger): a hand-made road in a tiles folder; a closed lane gives no plan
//! ("no lane path for road route"); and, with `pixi run campus`'s map here, the six campus
//! legs routed as `lane_graph:=lanelet2` routes them (gate 1's check).

use std::fs;
use std::path::{Path, PathBuf};

use costmap::Grid;
use lanelet_map::yaml::{Grid as LaneGrid, LaneItem, LineItem, StopItem};
use lanelet_map::{LaneLayer, LaneletMap, Origin, Paint};
use lattice_planner::lane::{Fallback, How, LaneRouter, LaneSettings};
use lattice_planner::{scenes, Pose};

fn never() -> bool {
    false
}

fn line(id: i64, paint: Paint, points: &[[f64; 2]]) -> LineItem {
    LineItem {
        id,
        paint,
        points: points.to_vec(),
    }
}

/// One lane east along y = 0 (3.5 m), 0-50 m then 50-100 m, a stop line at x = 50.
fn road(closed: bool) -> LaneLayer {
    LaneLayer {
        lines: vec![
            line(1, Paint::Kerb, &[[0.0, -1.75], [50.0, -1.75]]),
            line(2, Paint::Solid, &[[0.0, 1.75], [50.0, 1.75]]),
            line(3, Paint::Kerb, &[[50.0, -1.75], [100.0, -1.75]]),
            line(4, Paint::Solid, &[[50.0, 1.75], [100.0, 1.75]]),
        ],
        lanes: vec![
            LaneItem {
                id: 10,
                left: 2,
                right: 1,
                next: if closed { vec![] } else { vec![20] },
                dead_end: closed,
                stop: Some(30),
                ..LaneItem::default()
            },
            LaneItem {
                id: 20,
                left: 4,
                right: 3,
                dead_end: true,
                ..LaneItem::default()
            },
        ],
        stops: vec![StopItem {
            id: 30,
            lanes: vec![10],
            points: vec![[50.0, -1.75], [50.0, 1.75]],
        }],
    }
}

/// A tiles folder holding `layer`: a manifest, its `lanemap/`.
fn folder(name: &str, layer: &LaneLayer) -> PathBuf {
    let dir = std::env::temp_dir().join(format!("lattice-lanemap-{name}-{}", std::process::id()));
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).expect("a folder");
    let grid = LaneGrid {
        origin: [-64.0, -64.0],
        size: 64.0,
    };
    let n = layer.write_folder(&dir, &grid).expect("the lane layer");
    fs::write(
        dir.join("chunks.yaml"),
        format!("version: 3\norigin: [-64.0, -64.0]\nsize: 64.0\nlayers: {{lanemap: {n}}}\n"),
    )
    .expect("a manifest");
    dir
}

#[test]
fn along_the_lane_layer_and_its_stop_line() {
    let dir = folder("open", &road(false));
    let router = LaneRouter::from_lanemap(&dir, LaneSettings::default()).expect("loads");
    assert!(router.describe().starts_with("2 lanes (the lane layer in "));
    assert_eq!(router.lanemap(), Some(dir.as_path()));
    let grid = Grid::new((-20.0, -20.0), scenes::RESOLUTION, 560, 160, 0);
    let planner = scenes::planner(false);
    let got = router
        .plan(
            &planner,
            &grid,
            &Pose::new(2.0, 0.0, 0.0),
            &Pose::new(95.0, 0.0, 0.0),
            &never,
        )
        .expect("a path");
    assert!(matches!(got.how, How::Lane(m) if m > 80.0), "{:?}", got.how);
    assert!(got.plan.poses.iter().all(|p| p.y.abs() < 0.05));
    assert_eq!(got.stops.len(), 1);
}

#[test]
fn a_closed_lane_on_the_way_gives_no_plan_and_says_why() {
    let dir = folder("closed", &road(true));
    let router = LaneRouter::from_lanemap(&dir, LaneSettings::default()).expect("loads");
    let grid = Grid::new((-20.0, -20.0), scenes::RESOLUTION, 560, 160, 0);
    let planner = scenes::planner(false);
    let Err((_, how)) = router.plan_explained(
        &planner,
        &grid,
        &Pose::new(2.0, 0.0, 0.0),
        &Pose::new(95.0, 0.0, 0.0),
        &never,
    ) else {
        panic!("a plan past a closed lane");
    };
    assert_eq!(how, How::Lattice(Fallback::NoLanePath));
    assert_eq!(Fallback::NoLanePath.word(), "no lane path for road route");
    // Beside the lanes (a lot), a plan as before: the rule is only for two ends on lanes.
    let off = router
        .plan(
            &planner,
            &grid,
            &Pose::new(2.0, -13.0, 0.0),
            &Pose::new(40.0, -13.0, 0.0),
            &never,
        )
        .expect("the lattice");
    assert_ne!(off.how, How::Lattice(Fallback::NoLanePath));
}

#[test]
fn a_folder_without_the_layer_is_refused() {
    let dir = folder("none", &road(false));
    fs::write(
        dir.join("chunks.yaml"),
        "version: 3\norigin: [0.0, 0.0]\nsize: 64.0\nlayers: {ndt: 1}\n",
    )
    .expect("an old manifest");
    let err = LaneRouter::from_lanemap(&dir, LaneSettings::default()).expect_err("refused");
    assert!(err.to_string().contains("layers.lanemap"), "{err}");
}

/// The campus's legs (`tests/lanelet2.rs`): each from the last goal, the first and the
/// fourth from lot P4.
const LEGS: [(f64, f64, f64); 6] = [
    (73.0, -38.0, 45.0),
    (165.0, -111.0, -40.0),
    (139.0, -190.0, 109.0),
    (87.7, -72.6, -67.4),
    (139.9, -196.4, -67.0),
    (169.0, -337.4, -129.0),
];

fn campus_osm() -> Option<PathBuf> {
    let osm = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../../../../maps/campus/campus.osm");
    osm.is_file().then_some(osm)
}

/// The furthest a pose of either line is from the nearest of the other's (m).
fn apart(a: &[Pose], b: &[Pose]) -> f64 {
    let one = |x: &[Pose], y: &[Pose]| {
        x.iter()
            .map(|p| {
                y.iter()
                    .map(|q| (p.x - q.x).hypot(p.y - q.y))
                    .fold(f64::INFINITY, f64::min)
            })
            .fold(0.0, f64::max)
    };
    one(a, b).max(one(b, a))
}

#[test]
fn gate_one_the_campus_legs_route_over_the_same_lanes_as_lanelet2() {
    let Some(osm) = campus_osm() else {
        eprintln!("no maps/campus/campus.osm (pixi run campus): skipped");
        return;
    };
    let map = LaneletMap::from_osm(
        &fs::read_to_string(&osm).expect("campus.osm"),
        Origin::default(),
    )
    .expect("the campus's Lanelet2 map");
    let (layer, _) = LaneLayer::import(&map);
    let dir = folder("campus", &layer);
    let ours = LaneRouter::from_lanemap(&dir, LaneSettings::default()).expect("the lane layer");
    let theirs = LaneRouter::from_lanelets(map, LaneSettings::default());
    let radius = scenes::planner(true).turning_radius();
    let mut from = scenes::CAMPUS_START;
    for (i, &(x, y, deg)) in LEGS.iter().enumerate() {
        if i == 3 {
            from = scenes::CAMPUS_START;
        }
        let goal = Pose::new(x, y, deg.to_radians());
        let (a, b) = (
            ours.lane_line(&from, &goal, radius),
            theirs.lane_line(&from, &goal, radius),
        );
        assert_eq!(a.is_some(), b.is_some(), "leg {i}");
        if let (Some(a), Some(b)) = (a, b) {
            // Points every 0.5 m along each: their spacing, plus the 5 cm of the centres.
            let d = apart(&a, &b);
            eprintln!("leg {i}: {} poses, {d:.3} m apart", a.len());
            assert!(d <= 0.3, "leg {i}: {d:.3} m apart");
            assert!((a.len() as f64 - b.len() as f64).abs() <= 2.0, "leg {i}");
        }
        from = goal;
    }
}
