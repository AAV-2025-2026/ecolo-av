//! The lane layer plan, step 4, on the campus (when `maps/campus/chunks-1` holds the lane
//! layer, as `pixi run campus` makes it): every lane becomes a road the lanes layer draws.

use std::path::Path;
use std::time::Instant;

use costmap::lanes::{roads_from_lanemap, Lanes, Ramp};

#[test]
fn the_campus_lane_layer_draws_as_roads() {
    let tiles = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../../../../maps/campus/chunks-1");
    if !tiles.join("lanemap").is_dir() {
        eprintln!("no maps/campus/chunks-1/lanemap here (pixi run campus): skipped");
        return;
    }
    let start = Instant::now();
    let (layer, report) =
        lanelet_map::LaneLayer::load_checked(&tiles, &lanelet_map::Checks::default())
            .expect("the campus lane layer");
    assert!(report.ok(), "{}", report.summary());
    let map = layer.map();
    let roads = roads_from_lanemap(&map);
    let lanes = Lanes::new(roads, Ramp::default()).expect("good roads");
    let two_way = lanes.roads().iter().filter(|r| !r.oneway).count();
    eprintln!(
        "{} lanes -> {} roads ({two_way} two-way) in {:.2} s",
        map.lanelets().count(),
        lanes.roads().len(),
        start.elapsed().as_secs_f64()
    );
    // Every lane with a centre is a road; most campus streets are two-way.
    assert!(lanes.roads().len() * 100 >= map.lanelets().count() * 99);
    assert!(two_way * 2 > lanes.roads().len());
    for r in lanes.roads() {
        assert!(r.width > 1.0 && r.width < 14.0, "{r:?}");
    }
}
