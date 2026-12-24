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
            &Pose::new(2.0, 0.25, 0.0),
            &Pose::new(95.0, 0.25, 0.0),
            &never,
        )
        .expect("a path");
    assert!(matches!(got.how, How::Lane(m) if m > 80.0), "{:?}", got.how);
    // The kerb on the right: the lane's centre 0.25 m left of its lines' middle, between
    // the solid line and the edge line EDGE_INSET inside the kerb (19 Dec).
    assert!(got.plan.poses.iter().all(|p| (p.y - 0.25).abs() < 0.05));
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

/// [`road`] and a lot's aisle beside it: one lane east along y = -13, 0-40 m.
fn road_and_aisle(kind: Option<&str>) -> LaneLayer {
    let mut layer = road(false);
    layer
        .lines
        .push(line(5, Paint::None, &[[0.0, -14.75], [40.0, -14.75]]));
    layer
        .lines
        .push(line(6, Paint::None, &[[0.0, -11.25], [40.0, -11.25]]));
    layer.lanes.push(LaneItem {
        id: 40,
        left: 6,
        right: 5,
        dead_end: true,
        kind: kind.map(str::to_string),
        ..LaneItem::default()
    });
    layer
}

#[test]
fn a_lots_aisle_stays_on_the_map_but_the_planner_leaves_it_to_the_lattice() {
    // 19 Dec, the lane layer's gate 2: out of lot P4 along its aisles the car turned 424
    // degrees in 97 m, against 272 in 83 m by the lattice.
    let (start, goal) = (Pose::new(5.0, -13.0, 0.0), Pose::new(35.0, -13.0, 0.0));
    let service = LaneRouter::from_lanemap(
        &folder("service", &road_and_aisle(Some("service"))),
        LaneSettings::default(),
    )
    .expect("loads");
    assert!(service.describe().starts_with("3 lanes"));
    let along = service
        .lane_line(&start, &goal, 3.6)
        .expect("along the lane");
    assert!(along.iter().all(|p| (p.y + 13.0).abs() < 0.3));
    let layer = road_and_aisle(Some(lanelet_map::PARKING_AISLE));
    let dir = folder("aisle", &layer);
    // Kept in the map, as read.
    let (read, _) = LaneLayer::load(&dir).expect("reads");
    assert!(read.lane(40).is_some_and(|l| l.is_parking_aisle()));
    let aisle = LaneRouter::from_lanemap(&dir, LaneSettings::default()).expect("loads");
    assert!(aisle.describe().starts_with("2 lanes"));
    // Off the lanes now: the nearest lane is the road's, 13 m north.
    let road_line = aisle
        .lane_line(&start, &goal, 3.6)
        .expect("the road's lane");
    assert!(road_line.iter().all(|p| (p.y - 0.25).abs() < 0.05));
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
        // Legs 0 and 3 start in lot P4, among its aisles only: both leave the way out to
        // the lattice (19 Dec: the map tags its aisles since the fresh OpenStreetMap data).
        if from == scenes::CAMPUS_START {
            assert!(a.is_none(), "leg {i}: out of the lot by the lattice");
        }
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

/// Each pose of `a`'s distance to the polyline `b`, where its foot falls inside `b`:
/// sorted.
fn gaps(a: &[Pose], b: &[Pose]) -> Vec<f64> {
    let mut out: Vec<f64> = a
        .iter()
        .filter_map(|p| {
            b.windows(2)
                .filter_map(|w| {
                    let (dx, dy) = (w[1].x - w[0].x, w[1].y - w[0].y);
                    let l2 = dx * dx + dy * dy;
                    let t = ((p.x - w[0].x) * dx + (p.y - w[0].y) * dy) / l2.max(1e-12);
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

/// The heading turned over each metre, over the metre (1/m): RMS.
fn curvature_rms(line: &[Pose]) -> f64 {
    let k: Vec<f64> = line
        .windows(5)
        .map(|w| lattice_planner::curves::wrap(w[4].yaw - w[0].yaw) / 1.0)
        .collect();
    (k.iter().map(|v| v * v).sum::<f64>() / k.len().max(1) as f64).sqrt()
}

#[test]
fn gate_two_the_lane_layers_line_down_university_drive_is_lanes_yamls() {
    // 19 Dec, the lane layer's gate 2: its lanes ran to the kerb (the centre 0.25 m nearer
    // it than lanes.yaml's) and its points a metre apart were each a full-lock corner. Now
    // the two lines lie within 2 cm (median) and 5 cm (90 %), and bend alike.
    let Some(osm) = campus_osm() else {
        eprintln!("no maps/campus/campus.osm (pixi run campus): skipped");
        return;
    };
    let lanes_yaml = osm.with_file_name("lanes.yaml");
    let map = LaneletMap::from_osm(
        &fs::read_to_string(&osm).expect("campus.osm"),
        Origin::default(),
    )
    .expect("the campus's Lanelet2 map");
    let (layer, _) = LaneLayer::import(&map);
    let dir = folder("campus-gate2", &layer);
    let ours = LaneRouter::from_lanemap(&dir, LaneSettings::default()).expect("the lane layer");
    let yaml: serde_json::Value =
        serde_saphyr::from_str(&fs::read_to_string(&lanes_yaml).expect("lanes.yaml"))
            .expect("lanes.yaml parses");
    let roads = lattice_planner::lane::roads_from_json(&yaml).expect("its roads");
    let theirs = LaneRouter::new(roads, LaneSettings::default());
    let radius = scenes::planner(true).turning_radius();
    // University Drive: down it, and round the bend south (the university tour's legs 2, 3).
    for i in [4, 5] {
        let from = {
            let (x, y, deg) = LEGS[i - 1];
            Pose::new(x, y, deg.to_radians())
        };
        let (x, y, deg) = LEGS[i];
        let goal = Pose::new(x, y, deg.to_radians());
        let a = ours
            .lane_line(&from, &goal, radius)
            .expect("the lane layer's line");
        let b = theirs
            .lane_line(&from, &goal, radius)
            .expect("lanes.yaml's line");
        let g = gaps(&a, &b);
        let (median, ninety) = (g[g.len() / 2], g[g.len() * 9 / 10]);
        let (ka, kb) = (curvature_rms(&a), curvature_rms(&b));
        eprintln!("leg {i}: apart {median:.3} m median, {ninety:.3} m 90 %; curvature {ka:.4} against {kb:.4} 1/m");
        assert!(
            median <= 0.02 && ninety <= 0.05,
            "leg {i}: {median:.3}, {ninety:.3} m"
        );
        assert!(
            (ka - kb).abs() <= 0.005,
            "leg {i}: {ka:.4} against {kb:.4} 1/m"
        );
    }
}
