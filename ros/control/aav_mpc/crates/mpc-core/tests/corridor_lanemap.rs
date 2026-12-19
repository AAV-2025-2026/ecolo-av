//! The lane layer plan, step 5, on the campus (when `maps/campus/chunks-1` holds the lane
//! layer, as `pixi run campus` makes it): the corridor from the lane layer against the one
//! from `lanes.yaml`, along University Drive both ways.

use std::path::Path as FilePath;

use behaviour_core::lanes;
use mpc_core::corridor::{Frame, Keep, Lanes};
use mpc_core::path::Path;

/// Half the car (vehicle.yaml's body, 1.2 m wide) and the node's margin.
const KEEP: Keep = Keep {
    half_width: 0.6,
    margin: 0.2,
};

#[test]
fn the_campus_corridor_from_the_lane_layer_matches_lanes_yaml_on_university_drive() {
    let dir = FilePath::new(env!("CARGO_MANIFEST_DIR")).join("../../../../../maps/campus");
    let tiles = dir.join("chunks-1");
    if !(dir.join("lanes.yaml").is_file() && tiles.join("lanemap").is_dir()) {
        eprintln!("no maps/campus/chunks-1/lanemap here (pixi run campus): skipped");
        return;
    }
    let yaml_map = lanes::load(dir.join("lanes.yaml")).expect("lanes.yaml");
    let want = Lanes::new(yaml_map.clone(), KEEP).expect("lanes");
    let got = Lanes::load_lanemap(&tiles, KEEP).expect("the campus lane layer");
    let (mut both, mut only_one, mut apart) = (0_usize, 0_usize, Vec::new());
    for road in yaml_map
        .roads()
        .iter()
        .filter(|r| r.name == "University Drive")
    {
        // A one-way road (University Drive's divided stretches) only its own way.
        for way in [false, true]
            .into_iter()
            .filter(|&back| !(back && road.oneway))
        {
            // The path: lanes.yaml's lane centre along the road, this way, a pose every 0.5 m.
            let mut points = road.points.clone();
            if way {
                points.reverse();
            }
            let mut poses = Vec::new();
            for w in points.windows(2) {
                let ((ax, ay), (bx, by)) = (w[0], w[1]);
                let (len, h) = ((bx - ax).hypot(by - ay), (by - ay).atan2(bx - ax));
                let n = (len / 0.5).ceil().max(1.0) as usize;
                for i in 0..n {
                    let t = i as f64 / n as f64;
                    if let Some(lane) = yaml_map.lane_at(ax + t * (bx - ax), ay + t * (by - ay), h)
                    {
                        poses.push((lane.x, lane.y, h));
                    }
                }
            }
            poses.dedup_by(|a, b| (a.0 - b.0).hypot(a.1 - b.1) < 0.05);
            let Ok(path) = Path::new(&poses) else {
                continue;
            };
            let (a, b) = (
                want.corridor(&path, Frame::default()),
                got.corridor(&path, Frame::default()),
            );
            let mut s = 0.0;
            while s < path.length() {
                match (a.room_at(s), b.room_at(s)) {
                    (Some(p), Some(q)) => {
                        both += 1;
                        apart.push((p.left - q.left).abs().max((p.right - q.right).abs()));
                    }
                    (None, None) => {}
                    _ => only_one += 1,
                }
                s += 1.0;
            }
        }
    }
    apart.sort_by(f64::total_cmp);
    let at = |q: f64| {
        apart
            .get(((apart.len() as f64 - 1.0) * q) as usize)
            .copied()
            .unwrap_or(0.0)
    };
    eprintln!(
        "University Drive: {both} samples in both, {only_one} in one; the rooms apart: median \
         {:.2} m, 90% {:.2} m, most {:.2} m",
        at(0.5),
        at(0.9),
        at(1.0)
    );
    assert!(both > 200, "{both} samples");
    assert!(
        only_one * 20 < both,
        "{only_one} of {both} known in only one"
    );
    // The same room but at the joins, where the lane layer's lanes end short of the
    // junction and its curved joins take over.
    assert!(at(0.5) < 0.05, "the rooms {:.2} m apart (median)", at(0.5));
}
