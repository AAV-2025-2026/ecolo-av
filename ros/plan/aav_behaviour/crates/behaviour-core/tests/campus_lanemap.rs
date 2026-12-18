//! The lane layer plan, step 4, on the campus (when `maps/campus/chunks-1` holds the lane
//! layer, as `pixi run campus` makes it): behaviour reads the same stop lines and finds a
//! lane where lanes.yaml's roads are.

use std::f64::consts::PI;
use std::path::{Path, PathBuf};

use behaviour_core::lanes::{load, load_lanemap, load_stops};

/// The campus folder and its tiles with a lane layer, if this computer has them.
fn campus() -> Option<(PathBuf, PathBuf)> {
    let dir = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../../../../maps/campus");
    let tiles = dir.join("chunks-1");
    (dir.join("lanes.yaml").is_file() && tiles.join("lanemap").is_dir()).then_some((dir, tiles))
}

fn turn(a: f64, b: f64) -> f64 {
    ((a - b + PI).rem_euclid(2.0 * PI) - PI).abs()
}

#[test]
fn the_campus_lane_layer_gives_behaviour_the_same_stops_and_lanes_as_lanes_yaml() {
    let Some((dir, tiles)) = campus() else {
        eprintln!("no maps/campus/chunks-1/lanemap here (pixi run campus): skipped");
        return;
    };
    let (layer, stops, report) = load_lanemap(&tiles).expect("the campus lane layer");
    assert!(report.ok(), "{}", report.summary());
    // Every lanes.yaml stop line has one in the layer, within 1.8 m, the same way.
    let want = load_stops(dir.join("lanes.yaml")).expect("lanes.yaml's stops");
    for s in &want {
        let near = stops.iter().any(|t| {
            (t.at.0 - s.at.0).hypot(t.at.1 - s.at.1) < 1.8 && turn(t.heading, s.heading) < PI / 4.0
        });
        assert!(near, "no lane-layer stop line near {s:?}");
    }
    // Along each lanes.yaml road the Lanelet2 map has too, its lane (either way) is in the
    // layer. lanes.yaml also paints the public roads round the campus (Bronson Avenue,
    // Riverside Drive, Prince of Wales Drive, their unnamed ramps), which the campus's
    // Lanelet2 map, and so the lane layer, leaves out: those are skipped, and counted.
    let lanes_map = layer.lanemap().expect("the lane layer's lanes");
    let named: std::collections::HashSet<String> = lanes_map
        .lanelets()
        .map(|l| lanes_map.road_name(l.id))
        .collect();
    let roads = load(dir.join("lanes.yaml")).expect("lanes.yaml");
    let (mut asked, mut found) = (0_usize, 0_usize);
    let mut apart: Vec<f64> = Vec::new();
    let mut left_out: Vec<&str> = Vec::new();
    for road in roads.roads() {
        if !named.contains(&road.name) {
            left_out.push(&road.name);
            continue;
        }
        for w in road.points.windows(2) {
            let ((ax, ay), (bx, by)) = (w[0], w[1]);
            let heading = (by - ay).atan2(bx - ax);
            let (x, y) = ((ax + bx) / 2.0, (ay + by) / 2.0);
            if let Some(lane) = roads.lane_at(x, y, heading) {
                asked += 1;
                if let Some(other) = layer.lane_at(lane.x, lane.y, lane.heading) {
                    found += 1;
                    apart.push((other.x - lane.x).hypot(other.y - lane.y));
                }
            }
        }
    }
    left_out.sort_unstable();
    left_out.dedup();
    let share = found as f64 / asked.max(1) as f64;
    apart.sort_by(f64::total_cmp);
    let median = apart.get(apart.len() / 2).copied().unwrap_or(0.0);
    eprintln!(
        "lanes.yaml's lanes found in the lane layer: {found} of {asked} ({share:.3}), their \
         centres {median:.2} m apart (median); roads not in the Lanelet2 map: {left_out:?}"
    );
    // lanes.yaml's lane is a share of the road's width; Lanelet2's is the OSM lanes': the
    // two may differ by up to a lane's width where the counts differ, not more as a rule.
    assert!(
        median < 1.0,
        "the lane centres {median:.2} m apart (median)"
    );
    assert!(asked > 100 && share > 0.95, "{found} of {asked}");
}
