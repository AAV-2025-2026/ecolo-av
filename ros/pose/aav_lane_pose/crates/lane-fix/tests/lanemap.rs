//! The lane layer plan, step 6: lane pose on the road world's lane layer
//! (`aav_sim_models/worlds/road.lanemap`, read through lanelet-map) gives the fixes and the
//! refusals lanes.yaml's road gives.

use std::path::Path;

use lane_fix::lanes::{self, LaneMap, Road};
use lane_fix::{LanePose, Lines, Pose, Refusal, Seen, Settings};

fn seen(d: f64) -> Seen {
    Seen {
        offset: d,
        heading: 0.0,
        width: 3.5,
        lines: Lines::Both,
        confidence: 0.9,
        curvature: 0.0,
    }
}

fn at(x: f64, y: f64, yaw: f64) -> Pose {
    Pose { x, y, yaw }
}

/// The road world as lanes.yaml has it: two lanes since 20 Dec, its middle on y = 1.75.
fn lanes_yaml() -> LaneMap {
    LaneMap::new(vec![Road {
        name: "road".into(),
        points: vec![(-20.0, 1.75), (100.0, 1.75)],
        width: 8.0,
        lanes: 2,
        oneway: false,
        edge_inset: 0.5,
    }])
}

#[test]
fn the_road_worlds_lane_layer_fixes_and_refuses_as_lanes_yaml() {
    let dir = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../../../sim/aav_sim_models/worlds/road.lanemap");
    let (layer, stops, report) = lanes::load_lanemap(&dir).expect("the road world's lane layer");
    assert!(report.ok(), "{}", report.summary());
    assert_eq!(stops.len(), 1);
    let mut ours = LanePose::new(layer, Settings::default());
    let mut theirs = LanePose::new(lanes_yaml(), Settings::default());
    let cases = [
        (at(30.0, 0.5, 0.0), Some(seen(0.2))),
        (at(30.0, 3.4, std::f64::consts::PI), Some(seen(0.2))), // the west lane
        (at(60.0, 0.3, 0.05), Some(seen(-0.1))),
        (at(30.0, 8.0, 0.0), Some(seen(0.1))),
        (at(30.0, 0.0, 0.0), None),
    ];
    for (t, (pose, picture)) in cases.iter().enumerate() {
        let t = 10.0 * t as f64;
        let (a, b) = (
            ours.update(t, *pose, picture.as_ref()),
            theirs.update(t, *pose, picture.as_ref()),
        );
        match (&a, &b) {
            (Ok(p), Ok(q)) => {
                assert!(
                    (p.x - q.x).abs() < 1e-9 && (p.y - q.y).abs() < 1e-9,
                    "{p:?} {q:?}"
                );
                assert_eq!(p.road, q.road);
            }
            _ => assert_eq!(a, b, "{pose:?}"),
        }
    }
    // The road's far end: a junction, by either map.
    assert_eq!(
        ours.update(100.0, at(95.0, 0.0, 0.0), Some(&seen(0.1))),
        Err(Refusal::Junction)
    );
}
