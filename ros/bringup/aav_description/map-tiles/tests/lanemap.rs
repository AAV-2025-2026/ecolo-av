//! The lane layer in a tiles folder (the lane layer plan, step 2): a small `.osm` imported
//! (`lanemap-import`'s library) and tiled (`tile-layers --lanemap`'s), read back whole; a
//! rewrite of `chunks.yaml` keeps it; an old writer's folder is refused, and says why. On the
//! campus (when `maps/campus/campus.osm` is there): gate 1's same-lanes check.

use std::fs;
use std::path::{Path, PathBuf};

use lanelet_map::{Checks, LaneLayer, LaneletMap, LayerError, Origin};
use map_chunks::{Grid, Point};
use map_tiles::items::stops_from_lanes_yaml;
use map_tiles::write::{write_layers, Sources};
use map_tiles::{Layer, Manifest};

fn scratch(name: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!("map-tiles-lanemap-{name}-{}", std::process::id()));
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).expect("a scratch folder");
    dir
}

fn fixture() -> LaneletMap {
    let text = fs::read_to_string(
        Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures/two_lanes.osm"),
    )
    .expect("the fixture");
    LaneletMap::from_osm(&text, Origin::default()).expect("a Lanelet2 map")
}

/// A tiles folder of 16 m chunks from (-8, -8) holding the fixture's lane layer: its lanes
/// cross chunk edges at x = 8, 24, 40.
fn tiled(name: &str) -> (PathBuf, LaneLayer) {
    let dir = scratch(name);
    let mut manifest = Manifest::new(Grid::new(Point::new(-8.0, -8.0), 16.0).expect("a grid"));
    manifest.skipped.insert("cells".into(), 4);
    manifest.write(&dir).expect("a manifest");
    let (layer, _) = LaneLayer::import(&fixture());
    let written = write_layers(
        &dir,
        &Sources {
            lanemap: Some(&layer),
            ..Sources::default()
        },
    )
    .expect("the lane layer");
    // Home tiles: the lines starting at x = 0 and 20, the stop line at x = 40.
    assert_eq!(written.layers[&Layer::Lanemap], 3);
    (dir, layer)
}

#[test]
fn the_fixture_imports_tiles_and_loads_back_whole() {
    let (dir, mut layer) = tiled("whole");
    let (back, report) = LaneLayer::load_checked(&dir, &Checks::default()).expect("loads");
    layer.sort();
    assert_eq!(back, layer);
    assert!(report.ok());
    let m = Manifest::read(&dir).expect("the manifest");
    assert_eq!(m.next_id, Some(203));
    assert_eq!(m.skipped["cells"], 4, "a layer it doesn't know kept");
    // The same lanes, followers and stop line as the .osm.
    let osm = fixture();
    let ours = back.map();
    for l in osm.lanelets() {
        assert_eq!(
            ours.lanelet(l.id).map(|m| m.centre.clone()),
            Some(l.centre.clone())
        );
        assert_eq!(ours.following(l.id), osm.following(l.id));
    }
    assert_eq!(ours.stops_on(&[102]).len(), 1);
    assert_eq!(ours.road_name(101), "Test Road");
}

#[test]
fn a_rewrite_of_the_manifest_keeps_the_layer_and_next_id() {
    let (dir, _) = tiled("rewrite");
    let mut m = Manifest::read(&dir).expect("the manifest");
    m.datum = Some([45.0, -75.0]);
    m.write(&dir).expect("rewritten");
    let again = Manifest::read(&dir).expect("read again");
    assert_eq!(again.layers[&Layer::Lanemap], 3);
    assert_eq!(again.next_id, Some(203));
    assert!(LaneLayer::load(&dir).is_ok());
    // A second write never lowers next_id (ids once given are never given again).
    let mut m = again;
    m.next_id = Some(900);
    m.write(&dir).expect("raised");
    let (layer, _) = LaneLayer::import(&fixture());
    let after = write_layers(
        &dir,
        &Sources {
            lanemap: Some(&layer),
            ..Sources::default()
        },
    )
    .expect("written again");
    assert_eq!(after.next_id, Some(900));
}

#[test]
fn an_old_writers_folder_is_refused_with_a_clear_message() {
    // An old writer read the manifest, dropped the layer it didn't know, and wrote it back:
    // lanemap/ is there, chunks.yaml no longer lists it.
    let (dir, _) = tiled("old");
    let text = fs::read_to_string(dir.join("chunks.yaml")).expect("the manifest");
    let old: String = text
        .lines()
        .filter(|l| !l.contains("lanemap:") && !l.starts_with("next_id"))
        .map(|l| format!("{l}\n"))
        .collect();
    fs::write(dir.join("chunks.yaml"), old).expect("an old writer's manifest");
    let err = LaneLayer::load(&dir).expect_err("refused");
    assert!(matches!(err, LayerError::NoLayer(_)));
    let words = err.to_string();
    assert!(
        words.contains("layers.lanemap") && words.contains("old writer"),
        "{words}"
    );
}

/// The furthest a point of either line is from the other line (m).
fn hausdorff(a: &[lanelet_map::Point], b: &[lanelet_map::Point]) -> f64 {
    let off = |p: &lanelet_map::Point, line: &[lanelet_map::Point]| {
        line.windows(2)
            .map(|w| {
                let (dx, dy) = (w[1].x - w[0].x, w[1].y - w[0].y);
                let span = dx * dx + dy * dy;
                let t = if span > 0.0 {
                    (((p.x - w[0].x) * dx + (p.y - w[0].y) * dy) / span).clamp(0.0, 1.0)
                } else {
                    0.0
                };
                p.distance(lanelet_map::Point::new(w[0].x + t * dx, w[0].y + t * dy))
            })
            .fold(f64::INFINITY, f64::min)
    };
    let one = |x: &[lanelet_map::Point], y: &[lanelet_map::Point]| {
        x.iter().map(|p| off(p, y)).fold(0.0, f64::max)
    };
    one(a, b).max(one(b, a))
}

/// The campus folder made by `pixi run campus`, if this computer has it.
fn campus() -> Option<PathBuf> {
    let dir = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../../../maps/campus");
    dir.join("campus.osm").is_file().then_some(dir)
}

#[test]
fn gate_one_the_campus_layer_holds_the_osm_lanes_and_every_stop_line() {
    let Some(dir) = campus() else {
        eprintln!("no maps/campus/campus.osm here (pixi run campus): skipped");
        return;
    };
    let osm = LaneletMap::from_osm(
        &fs::read_to_string(dir.join("campus.osm")).expect("campus.osm"),
        Origin::default(),
    )
    .expect("the campus's Lanelet2 map");
    let (layer, done) = LaneLayer::import(&osm);
    let report = lanelet_map::validate::validate(&layer, &Checks::default());
    assert!(report.ok(), "{}", report.summary());
    let ours = layer.map();
    // The same lanes, centre lines within 5 cm, the same followers.
    assert_eq!(ours.lanelets().count(), osm.lanelets().count());
    for l in osm.lanelets() {
        let mine = ours.lanelet(l.id).expect("the same lanelet");
        // Within 5 cm both ways (points to 1 cm can add or drop a resampled point).
        let apart = hausdorff(&mine.centre, &l.centre);
        assert!(
            apart <= 0.05,
            "lanelet {}: centre lines {apart:.3} m apart",
            l.id
        );
        assert_eq!(
            ours.following(l.id),
            osm.following(l.id),
            "lanelet {}",
            l.id
        );
    }
    // The same number of stop lines as Lanelet2's, and each of lanes.yaml's stops (one a
    // sign, across every lane that stops) has a lane's stop line within half its width.
    let lanelet2_stops = osm.rules().filter(|r| r.is_stop()).count();
    assert_eq!(done.stops, lanelet2_stops);
    let yaml = fs::read_to_string(dir.join("lanes.yaml")).expect("lanes.yaml");
    let stops = stops_from_lanes_yaml(&yaml).expect("its stops");
    let middles: Vec<Point> = layer
        .stops
        .iter()
        .map(|s| {
            let (a, b) = (s.points[0], s.points[s.points.len() - 1]);
            Point::new((a[0] + b[0]) / 2.0, (a[1] + b[1]) / 2.0)
        })
        .collect();
    for stop in &stops {
        let near = middles
            .iter()
            .map(|m| (m.x - stop.x).hypot(m.y - stop.y))
            .fold(f64::INFINITY, f64::min);
        assert!(
            near <= 1.8,
            "lanes.yaml's stop at ({}, {}): {near:.2} m",
            stop.x,
            stop.y
        );
    }
}
