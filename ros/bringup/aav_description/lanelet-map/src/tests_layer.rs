//! The lane layer: its files, the validator's rules, `reversed`, the lane at a point.
//!
//! A two-way road, east and west, its middle line drawn once (west's lane `reversed`):
//!
//! ```text
//!  y = 7  ════════ 3 (kerb) ═══════╦═══════ 13 (kerb) ═══════   ◀── 11, then 21 (reversed)
//!  y = 3.5 ─────── 2 (solid) ──────╫─────── 12 (solid) ──────
//!  y = 0  ════════ 1 (kerb) ═══════╩═══════ 11 (kerb) ═══════   ──▶ 10, then 20
//!        x=0                     x=50                    x=100
//! ```

use std::path::PathBuf;

use super::tests::road;
use super::*;
use crate::yaml::{read_manifest, Grid, LaneItem, LineItem, StopItem, FOLDER, MANIFEST};

fn line(id: Id, paint: Paint, points: &[[f64; 2]]) -> LineItem {
    LineItem {
        id,
        paint,
        points: points.to_vec(),
    }
}

/// The road above: lanes 10 → 20 east, 21 → 11 west; a stop line 90 at x = 100 on 20,
/// a dead end both ways at the far ends.
fn two_way() -> LaneLayer {
    let lanes = vec![
        LaneItem {
            id: 10,
            left: 2,
            right: 1,
            next: vec![20],
            opposite: Some(11),
            road: Some("Library Road".into()),
            kind: Some("service".into()),
            speed: Some(4.0),
            ..LaneItem::default()
        },
        LaneItem {
            id: 20,
            left: 12,
            right: 111,
            opposite: Some(21),
            dead_end: true,
            stop: Some(90),
            road: Some("Library Road".into()),
            ..LaneItem::default()
        },
        LaneItem {
            id: 21,
            left: 12,
            right: 13,
            reversed: true,
            next: vec![11],
            opposite: Some(20),
            road: Some("Library Road".into()),
            ..LaneItem::default()
        },
        LaneItem {
            id: 11,
            left: 2,
            right: 3,
            reversed: true,
            opposite: Some(10),
            dead_end: true,
            road: Some("Library Road \"west\"".into()),
            ..LaneItem::default()
        },
    ];
    LaneLayer {
        lines: vec![
            line(1, Paint::Kerb, &[[0.0, 0.0], [50.0, 0.0]]),
            line(2, Paint::Solid, &[[0.0, 3.5], [50.0, 3.5]]),
            line(3, Paint::Kerb, &[[0.0, 7.0], [50.0, 7.0]]),
            line(111, Paint::Kerb, &[[50.0, 0.0], [100.0, 0.0]]),
            line(12, Paint::Solid, &[[50.0, 3.5], [100.0, 3.5]]),
            line(13, Paint::Kerb, &[[50.0, 7.0], [100.0, 7.0]]),
        ],
        lanes,
        stops: vec![StopItem {
            id: 90,
            lanes: vec![20],
            points: vec![[100.0, 0.0], [100.0, 3.5]],
        }],
    }
}

fn errors(layer: &LaneLayer, rule: &str) -> usize {
    validate::validate(layer, &Checks::default())
        .problems
        .iter()
        .filter(|p| p.level == Level::Error && p.rule == rule)
        .count()
}

#[test]
fn a_lane_layer_round_trips_through_its_text() {
    let mut layer = two_way();
    let text = layer.to_yaml();
    let back = LaneLayer::from_yaml(&text, &PathBuf::from("t.yaml")).unwrap();
    layer.sort();
    assert_eq!(back, layer);
    // The writer's own rules: one line each, flow style, decimals always.
    assert!(text.contains("- {id: 1, paint: kerb, points: [[0.0, 0.0], [50.0, 0.0]]}"));
    assert!(text.contains("  road: \"Library Road \\\"west\\\"\""));
    assert_eq!(back.to_yaml(), text);
}

#[test]
fn a_bad_file_or_another_version_is_refused_naming_it() {
    let path = PathBuf::from("lanemap/3_2.yaml");
    let bad = LaneLayer::from_yaml("version: 1\nlanes: [{id: 1}]\n", &path).unwrap_err();
    assert!(bad.to_string().contains("lanemap/3_2.yaml"), "{bad}");
    let v2 = LaneLayer::from_yaml("version: 2\n", &path).unwrap_err();
    assert_eq!(v2, LayerError::Version(path.clone(), 2));
    let typo = LaneLayer::from_yaml(
        "version: 1\nlines: [{id: 1, paint: wavy, points: []}]\n",
        &path,
    );
    assert!(typo.is_err());
}

/// A tiles folder with only a `chunks.yaml`: 64 m tiles from (-100, -100).
fn folder(name: &str, lanemap: Option<usize>) -> PathBuf {
    let dir = std::env::temp_dir().join(format!("lanelet-map-{name}-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let layers = lanemap.map_or(String::new(), |n| {
        format!("layers: {{lanemap: {n}, ndt: 3}}\n")
    });
    std::fs::write(
        dir.join(MANIFEST),
        format!(
            "version: 3\norigin: [-100.0, -100.0]\nsize: 64.0\n{layers}next_id: 200\njoined: []\n"
        ),
    )
    .unwrap();
    dir
}

const GRID: Grid = Grid {
    origin: [-100.0, -100.0],
    size: 64.0,
};

#[test]
fn each_item_goes_to_its_home_tile_whole_and_the_folder_loads_back() {
    let layer = two_way();
    let tiles = layer.tiles(&GRID);
    // Home: the first point (a lane's: its left line's first). x = 0 and 50 are tile 1,
    // x = 100 is not a first point of anything; lines starting at x = 50 sit in tile 2.
    assert_eq!(
        tiles.keys().copied().collect::<Vec<_>>(),
        vec![(1, 1), (2, 1), (3, 1)]
    );
    assert_eq!(
        tiles[&(1, 1)]
            .lanes
            .iter()
            .map(|l| l.id)
            .collect::<Vec<_>>(),
        vec![10, 11]
    );
    assert_eq!(tiles[&(3, 1)].stops.len(), 1);
    let dir = folder("load", Some(3));
    assert_eq!(layer.write_folder(&dir, &GRID).unwrap(), 3);
    let (back, grid) = LaneLayer::load(&dir).unwrap();
    let mut want = layer.clone();
    want.sort();
    assert_eq!(back, want);
    assert_eq!(grid, GRID);
    assert_eq!(read_manifest(&dir).unwrap().2, Some(200));
    let (_, report) = LaneLayer::load_checked(&dir, &Checks::default()).unwrap();
    assert!(report.ok(), "{:?}", report.problems);
}

#[test]
fn a_folder_without_the_layer_or_with_a_tile_missing_is_refused() {
    let none = folder("none", None);
    let err = LaneLayer::load(&none).unwrap_err();
    assert_eq!(err, LayerError::NoLayer(none.clone()));
    assert!(err.to_string().contains("layers.lanemap"));
    let zero = folder("zero", Some(0));
    assert!(matches!(
        LaneLayer::load(&zero),
        Err(LayerError::NoLayer(_))
    ));
    let short = folder("short", Some(4));
    two_way().write_folder(&short, &GRID).unwrap();
    assert!(matches!(
        LaneLayer::load(&short),
        Err(LayerError::Count {
            listed: 4,
            found: 3,
            ..
        })
    ));
    let broken = folder("broken", Some(3));
    two_way().write_folder(&broken, &GRID).unwrap();
    std::fs::write(
        broken.join(FOLDER).join("1_1.yaml"),
        "version: 1\nlanes: [[\n",
    )
    .unwrap();
    assert!(matches!(
        LaneLayer::load(&broken),
        Err(LayerError::Parse(..))
    ));
}

#[test]
fn a_map_with_an_error_is_refused_at_load() {
    let dir = folder("invalid", Some(3));
    let mut layer = two_way();
    layer.lanes[0].next = vec![999];
    layer.write_folder(&dir, &GRID).unwrap();
    let err = LaneLayer::load_checked(&dir, &Checks::default()).unwrap_err();
    assert!(
        matches!(&err, LayerError::Invalid(e) if e.len() == 1),
        "{err}"
    );
}

#[test]
fn the_good_map_passes_every_rule() {
    let report = validate::validate(
        &two_way(),
        &Checks {
            min_width: 1.5,
            turning_radius: 3.6,
        },
    );
    assert!(report.ok(), "{:?}", report.problems);
    // Two lanes nothing leads into: the road's two ends.
    assert_eq!(report.of("way_in").count(), 2);
}

#[test]
fn ids_twice_or_links_to_nothing_are_errors() {
    let mut twice = two_way();
    twice.stops[0].id = 13; // a line's id
    assert!(errors(&twice, "ids") >= 1);
    let mut nothing = two_way();
    nothing.lanes[2].next = vec![77];
    assert_eq!(errors(&nothing, "ids"), 1);
    let mut wrong_kind = two_way();
    wrong_kind.lanes[0].left = 20; // a lane, not a line
    assert!(errors(&wrong_kind, "ids") >= 1);
}

#[test]
fn links_must_go_both_ways_and_opposite_lanes_share_a_line() {
    let mut one_way = two_way();
    one_way.lanes[0].opposite = Some(21); // 21's opposite is 20
    assert!(errors(&one_way, "links") >= 1);
    let mut apart = two_way();
    apart.lanes[0].left_lane = Some(21);
    assert!(errors(&apart, "links") >= 1);
    let mut far = two_way();
    far.lanes[1].opposite = Some(11);
    far.lanes[3].opposite = Some(20);
    far.lanes[0].opposite = None;
    far.lanes[2].opposite = None;
    assert!(errors(&far, "opposite") >= 1);
}

#[test]
fn a_gap_crossed_lines_or_no_way_out_are_errors() {
    let mut gap = two_way();
    gap.lines[3].points[0] = [50.2, 0.0]; // 20's right line starts 20 cm on
    assert_eq!(errors(&gap, "gaps"), 1);
    let mut crossed = two_way();
    crossed.lines[1].points = vec![[0.0, 3.5], [50.0, -1.0]];
    assert!(errors(&crossed, "lines") >= 1);
    let mut stuck = two_way();
    stuck.lanes[1].dead_end = false;
    assert_eq!(errors(&stuck, "reachable"), 1);
}

#[test]
fn a_stop_line_off_its_lanes_end_or_not_listing_its_lane_is_an_error() {
    let mut off = two_way();
    off.stops[0].points = vec![[99.0, 10.0], [99.0, 12.0]];
    assert_eq!(errors(&off, "stops"), 1);
    let mut unlisted = two_way();
    unlisted.stops[0].lanes = vec![];
    assert_eq!(errors(&unlisted, "stops"), 1);
}

#[test]
fn a_narrow_wide_or_tight_lane_is_a_warning_only() {
    let checks = Checks {
        min_width: 4.0,
        turning_radius: 0.0,
    };
    let report = validate::validate(&two_way(), &checks);
    assert!(report.ok());
    assert_eq!(report.of("width").count(), 4);
    let mut wide = two_way();
    wide.lines[2].points = vec![[0.0, 10.0], [50.0, 10.0]];
    assert_eq!(
        validate::validate(&wide, &Checks::default())
            .of("width")
            .count(),
        1
    );
    // A quarter circle of 3 m radius against a planning radius of 3.6 m.
    let arc = |r: f64| -> Vec<[f64; 2]> {
        (0..=9)
            .map(|k| {
                let a = f64::from(k) * std::f64::consts::FRAC_PI_2 / 9.0;
                [r * a.sin(), 3.0 - r * a.cos()]
            })
            .collect()
    };
    let tight = LaneLayer {
        lines: vec![
            line(1, Paint::None, &arc(1.25)),
            line(2, Paint::None, &arc(4.75)),
        ],
        lanes: vec![LaneItem {
            id: 3,
            left: 1,
            right: 2,
            dead_end: true,
            ..LaneItem::default()
        }],
        stops: vec![],
    };
    // Left inside the turn: the lane turns left round (0, r). Its centre: r = 3.
    let report = validate::validate(
        &tight,
        &Checks {
            min_width: 0.0,
            turning_radius: 3.6,
        },
    );
    assert!(report.ok(), "{:?}", report.problems);
    assert_eq!(report.of("radius").count(), 1, "{:?}", report.problems);
}

#[test]
fn a_reversed_lane_runs_its_lines_last_point_to_first() {
    let map = two_way().map();
    let west = map.lanelet(11).unwrap();
    // Each lane runs to its kerb: its centre half EDGE_INSET off the middle, where
    // lanes.yaml's lane centre is (between the middle and the edge line).
    assert_eq!(west.centre.first().copied(), Some(Point::new(50.0, 5.0)));
    assert_eq!(west.centre.last().copied(), Some(Point::new(0.0, 5.0)));
    let east = map.lanelet(10).unwrap();
    assert_eq!(east.centre.first().copied(), Some(Point::new(0.0, 2.0)));
    // Routing as from Lanelet2: the followers, the stop line, the road.
    assert_eq!(map.following(21), &[11]);
    assert_eq!(map.following(10), &[20]);
    let route = map.route(10, 20).unwrap();
    assert_eq!(route, vec![10, 20]);
    assert_eq!(map.stops_on(&route).len(), 1);
    assert_eq!(map.road_name(11), "Library Road \"west\"");
}

#[test]
fn the_lane_at_a_point_is_the_one_driven_that_way_with_its_bounds() {
    let map = two_way().map();
    let east = map.lane_at(20.0, 2.0, 0.1, 0.8, 0.5).unwrap();
    assert_eq!(east.lanelet, 10);
    // The centre between the middle line and the edge line, as lanes.yaml's (19 Dec).
    assert!((east.y - 2.0).abs() < 1e-9 && east.heading.abs() < 1e-9);
    // Soft: left the middle line; right EDGE_INSET inside the kerb (lanes.yaml's edge line).
    assert!((east.left_soft - 1.5).abs() < 1e-9);
    assert!(
        (east.right_soft - (2.0 - EDGE_INSET)).abs() < 1e-9,
        "{east:?}"
    );
    // Hard: right at the kerb; left across the west lane to its kerb.
    assert!((east.right_hard - 2.0).abs() < 1e-9);
    assert!((east.left_hard - 5.0).abs() < 1e-9, "{east:?}");
    let west = map.lane_at(20.0, 2.0, 3.1, 0.8, 0.5).unwrap();
    assert_eq!(
        west.lanelet, 11,
        "the same place driven west: the west lane"
    );
    assert!((west.y - 5.0).abs() < 1e-9);
    assert!(map.lane_at(20.0, 20.0, 0.0, 0.8, 0.5).is_none());
    assert!(
        map.lane_at(20.0, 2.0, 1.57, 0.8, 0.5).is_none(),
        "across the road"
    );
    assert_eq!(
        map.roads_at(20.0, 3.4, 0.2),
        vec![
            "Library Road".to_string(),
            "Library Road \"west\"".to_string()
        ]
    );
}

#[test]
fn a_lane_with_one_the_other_way_beyond_its_left_line_is_on_a_two_way_road() {
    let map = two_way().map();
    assert!(map.oncoming_beside(10, 20.0, 1.75, 0.0, 1.75));
    assert!(map.oncoming_beside(11, 20.0, 5.25, std::f64::consts::PI, 1.75));
    let mut one_way = two_way();
    one_way.lanes.retain(|l| l.id == 10 || l.id == 20);
    for l in &mut one_way.lanes {
        l.opposite = None;
    }
    assert!(!one_way.map().oncoming_beside(10, 20.0, 1.75, 0.0, 1.75));
}

#[test]
fn a_one_lane_road_both_ways_has_its_kerbs_an_edge_inset_beyond_its_lines() {
    // The road world: two lanes over the same two lines, one reversed.
    let layer = LaneLayer {
        lines: vec![
            line(1, Paint::Solid, &[[0.0, -1.75], [50.0, -1.75]]),
            line(2, Paint::Solid, &[[0.0, 1.75], [50.0, 1.75]]),
        ],
        lanes: vec![
            LaneItem {
                id: 10,
                left: 2,
                right: 1,
                opposite: Some(11),
                dead_end: true,
                ..LaneItem::default()
            },
            LaneItem {
                id: 11,
                left: 1,
                right: 2,
                reversed: true,
                opposite: Some(10),
                dead_end: true,
                ..LaneItem::default()
            },
        ],
        stops: Vec::new(),
    };
    let map = layer.map();
    for heading in [0.0, std::f64::consts::PI] {
        let lane = map.lane_at(20.0, 0.3, heading, 0.8, 0.5).unwrap();
        assert!(
            (lane.left_hard - (1.75 + EDGE_INSET)).abs() < 1e-9,
            "{lane:?}"
        );
        assert!(
            (lane.right_hard - (1.75 + EDGE_INSET)).abs() < 1e-9,
            "{lane:?}"
        );
    }
}

#[test]
fn a_lane_with_no_kerb_drawn_has_its_kerb_an_edge_inset_beyond() {
    let mut layer = two_way();
    layer.lines[0].paint = Paint::Solid;
    let east = layer.map().lane_at(20.0, 2.0, 0.0, 0.8, 0.5).unwrap();
    assert!((east.right_hard - (1.75 + EDGE_INSET)).abs() < 1e-9);
    assert!(
        (east.right_soft - 1.75).abs() < 1e-9,
        "a painted line is its own soft bound"
    );
}

#[test]
fn a_lanelet2_map_imports_with_the_same_lanes_followers_and_stops() {
    let osm = LaneletMap::from_osm(&road("dashed"), Origin::default()).unwrap();
    let (layer, report) = LaneLayer::import(&osm);
    assert_eq!((report.lanes, report.lines, report.stops), (4, 6, 1));
    let ours = layer.map();
    for l in osm.lanelets() {
        let mine = ours.lanelet(l.id).unwrap();
        assert_eq!(mine.centre, l.centre, "lanelet {}", l.id);
        assert_eq!(ours.following(l.id), osm.following(l.id));
        assert_eq!(ours.beside(l.id), osm.beside(l.id));
        assert_eq!(
            mine.speed_limit.map(|v| (v * 100.0).round()),
            l.speed_limit.map(|v| (v * 100.0).round())
        );
    }
    assert_eq!(ours.stops_on(&[102]).len(), 1);
    assert_eq!(layer.lane(101).unwrap().left_lane, Some(201));
    assert_eq!(layer.lane(201).unwrap().right_lane, Some(101));
    let lane = layer.lane(102).unwrap();
    assert_eq!((lane.stop, lane.dead_end), (Some(30), true));
    assert!(validate::validate(&layer, &Checks::default()).ok());
    // The same route either way.
    assert_eq!(ours.route(101, 202), osm.route(101, 202));
}

#[test]
fn a_two_way_middle_drawn_once_a_way_becomes_one_line_and_opposite_lanes() {
    // Lanelet2 as tools/campus_lanelet.py draws it: each way its own middle line.
    let mut layer = LaneLayer {
        lines: vec![
            line(1, Paint::Solid, &[[0.0, 0.0], [50.0, 0.0]]),
            line(2, Paint::Solid, &[[0.0, 3.5], [50.0, 3.5]]),
            line(3, Paint::Solid, &[[50.0, 3.5], [0.0, 3.5]]),
            line(4, Paint::Solid, &[[50.0, 7.0], [0.0, 7.0]]),
        ],
        lanes: vec![
            LaneItem {
                id: 10,
                left: 2,
                right: 1,
                dead_end: true,
                ..LaneItem::default()
            },
            LaneItem {
                id: 11,
                left: 3,
                right: 4,
                dead_end: true,
                ..LaneItem::default()
            },
        ],
        stops: vec![],
    };
    let before = layer.map();
    let (middles, reversed) = layer.join_middles();
    assert_eq!((middles, reversed), (1, 1));
    assert_eq!(layer.lines.len(), 3);
    let west = layer.lane(11).unwrap();
    assert_eq!(
        (west.left, west.reversed, west.opposite),
        (2, true, Some(10))
    );
    assert_eq!(layer.lane(10).unwrap().opposite, Some(11));
    assert_eq!(layer.line(4).unwrap().points, vec![[0.0, 7.0], [50.0, 7.0]]);
    let after = layer.map();
    for id in [10, 11] {
        assert_eq!(
            after.lanelet(id).unwrap().centre,
            before.lanelet(id).unwrap().centre
        );
    }
    assert!(validate::validate(&layer, &Checks::default()).ok());
}

#[test]
fn a_lane_beside_with_no_link_is_found_where_its_line_lies_on_ours() {
    // The two ways each with its own middle, not joined (their ends differ): no opposite.
    let layer = LaneLayer {
        lines: vec![
            line(1, Paint::Kerb, &[[0.0, 0.0], [50.0, 0.0]]),
            line(2, Paint::Solid, &[[0.0, 3.5], [50.0, 3.5]]),
            line(3, Paint::Solid, &[[48.0, 3.5], [2.0, 3.5]]),
            line(4, Paint::Kerb, &[[48.0, 7.0], [2.0, 7.0]]),
        ],
        lanes: vec![
            LaneItem {
                id: 10,
                left: 2,
                right: 1,
                dead_end: true,
                ..LaneItem::default()
            },
            LaneItem {
                id: 11,
                left: 3,
                right: 4,
                dead_end: true,
                ..LaneItem::default()
            },
        ],
        stops: vec![],
    };
    let east = layer.map().lane_at(20.0, 1.0, 0.0, 0.8, 0.5).unwrap();
    assert!((east.left_hard - 5.0).abs() < 1e-9, "{east:?}");
    assert!((east.right_hard - 2.0).abs() < 1e-9);
}

#[test]
fn a_stop_line_across_a_lane_that_runs_on_past_it_is_a_warning() {
    let mut past = two_way();
    past.stops[0].points = vec![[99.0, -0.5], [99.0, 3.4]];
    let report = validate::validate(&past, &Checks::default());
    assert!(report.ok(), "{:?}", report.problems);
    assert_eq!(report.of("stops").count(), 1);
}

#[test]
fn a_lots_aisle_imports_as_a_parking_aisle_lane_and_a_road_by_its_highway_tag() {
    // Two lanelets along y = 0: a lot's aisle (OpenStreetMap's service=parking_aisle), then
    // a tertiary road; and one with no highway tag (another team's Lanelet2 map).
    let node = |id: i64, x: f64, y: f64| {
        format!(
            r#"<node id="{id}" lat="0" lon="0"><tag k="local_x" v="{x}"/><tag k="local_y" v="{y}"/></node>"#
        )
    };
    let way = |id: i64, a: i64, b: i64| {
        format!(
            r#"<way id="{id}"><nd ref="{a}"/><nd ref="{b}"/><tag k="type" v="line_thin"/></way>"#
        )
    };
    let lanelet = |id: i64, left: i64, right: i64, tags: &str| {
        format!(
            r#"<relation id="{id}"><member type="way" role="left" ref="{left}"/><member type="way" role="right" ref="{right}"/><tag k="type" v="lanelet"/>{tags}</relation>"#
        )
    };
    let parts = [
        node(1, 0.0, 0.0),
        node(2, 10.0, 0.0),
        node(3, 20.0, 0.0),
        node(4, 30.0, 0.0),
        node(5, 0.0, 3.5),
        node(6, 10.0, 3.5),
        node(7, 20.0, 3.5),
        node(8, 30.0, 3.5),
        way(11, 1, 2),
        way(12, 5, 6),
        way(13, 2, 3),
        way(14, 6, 7),
        way(15, 3, 4),
        way(16, 7, 8),
        lanelet(
            100,
            12,
            11,
            r#"<tag k="highway" v="service"/><tag k="service" v="parking_aisle"/>"#,
        ),
        lanelet(200, 14, 13, r#"<tag k="highway" v="tertiary"/>"#),
        lanelet(300, 16, 15, ""),
    ];
    let osm = format!("<osm>{}</osm>", parts.concat());
    let map = LaneletMap::from_osm(&osm, Origin::default()).unwrap();
    let (layer, _) = LaneLayer::import(&map);
    let kind = |id: Id| layer.lane(id).unwrap().kind.clone();
    assert_eq!(kind(100).as_deref(), Some(PARKING_AISLE));
    assert_eq!(kind(200).as_deref(), Some("tertiary"));
    assert_eq!(kind(300), None);
    assert!(layer.lane(100).unwrap().is_parking_aisle());
    assert!(!layer.lane(200).unwrap().is_parking_aisle());
    // Kept through the text and into the routing model.
    let back = LaneLayer::from_yaml(&layer.to_yaml(), &PathBuf::from("t.yaml")).unwrap();
    assert!(back.lane(100).unwrap().is_parking_aisle());
    assert_eq!(
        back.map().lanelet(200).unwrap().kind.as_deref(),
        Some("tertiary")
    );
}
