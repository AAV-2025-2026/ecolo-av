//! `aav_things`' tests, ported: test_things.py, test_background.py, test_naming.py,
//! test_tf_wait.py, test_looks.py. Their random runs use a small generator of our own;
//! the Python's exact runs are in `tests/vectors.rs`.

use std::{collections::HashMap, collections::HashSet, f64::consts::PI, fs, path::PathBuf};

use crate::{
    background::{new_only, Background, ChunkBackground},
    groups::{group, to_frame, Group, GroupShape},
    looks,
    naming::{
        best_label, iou, project, side_overlap, thing_box, Axes, Camera, CameraMount, Lens, Namer,
        Place, Seen, Standing, CAR_SIZED,
    },
    pairwise_sum,
    radar::{clusters, RadarPoint},
    tf_wait::{decide, Look, Step, WaitShape, Waiting},
    tracker::{ground_radial_speed, predict, RadarCluster, Tracker, TrackerShape},
    Pose2, UNKNOWN,
};

/// A thing standing at (x, y) in base_link, `length` x `width` x `height` (m).
fn standing(x: f64, y: f64, length: f64, width: f64, height: f64) -> Standing {
    Standing {
        x,
        y,
        length,
        width,
        height,
        yaw: 0.0,
    }
}
use nalgebra::{Matrix4, Vector4};

fn close(a: f64, b: f64, tol: f64) -> bool {
    (a - b).abs() <= tol
}

/// A small, fixed random number generator (SplitMix64), so the runs repeat.
struct Rng(u64);

impl Rng {
    fn next(&mut self) -> f64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^= z >> 31;
        (z >> 11) as f64 / (1u64 << 53) as f64
    }

    fn uniform(&mut self, lo: f64, hi: f64) -> f64 {
        lo + (hi - lo) * self.next()
    }

    /// Roughly normal: the sum of 12 uniforms, less 6.
    fn normal(&mut self, sigma: f64) -> f64 {
        sigma * ((0..12).map(|_| self.next()).sum::<f64>() - 6.0)
    }
}

/// The cube centres aav_voxels_py would send for an upright box.
fn cubes(x: f64, y: f64, length: f64, width: f64, height: f64) -> Vec<[f64; 3]> {
    let size = 0.25;
    let range = |from: f64, to: f64| {
        (0..)
            .map(move |i| from + f64::from(i) * size)
            .take_while(move |v| *v < to)
    };
    let mut out = Vec::new();
    for a in range(x - length / 2.0 + size / 2.0, x + length / 2.0) {
        for b in range(y - width / 2.0 + size / 2.0, y + width / 2.0) {
            for c in range(0.3 + size / 2.0, height) {
                out.push([a, b, c]);
            }
        }
    }
    out
}

fn unit_box(x: f64, y: f64) -> Vec<[f64; 3]> {
    cubes(x, y, 1.0, 1.0, 1.0)
}

fn seen(x: f64, y: f64) -> Group {
    Group {
        x,
        y,
        length: 1.0,
        width: 1.0,
        height: 1.0,
        cubes: 16,
    }
}

const HERE: [f64; 2] = [0.0, 0.0];

// --- grouping ---------------------------------------------------------------------------

#[test]
fn two_boxes_apart_are_two_groups() {
    let found = group(
        &[unit_box(5.0, 0.0), unit_box(5.0, 3.0)].concat(),
        &GroupShape::default(),
    );
    assert_eq!(found.len(), 2);
    assert!(close(found[0].x, 5.0, 1e-9) && close(found[0].y, 0.0, 1e-9));
    assert!(close(found[1].x, 5.0, 1e-9) && close(found[1].y, 3.0, 1e-9));
    assert!(found
        .iter()
        .all(|g| close(g.length, 1.0, 1e-9) && close(g.width, 1.0, 1e-9)));
}

#[test]
fn boxes_closer_than_the_gap_are_one() {
    let shape = GroupShape::default();
    let found = group(&[unit_box(5.0, 0.0), unit_box(5.0, 1.25)].concat(), &shape);
    assert_eq!(found.len(), 1);
    assert!(close(found[0].width, 2.25, 1e-9));
    let apart = group(&[unit_box(5.0, 0.0), unit_box(5.0, 1.5)].concat(), &shape);
    assert_eq!(apart.len(), 2);
}

#[test]
fn a_lone_cube_is_noise_and_a_wall_is_not_a_thing() {
    let mut points = cubes(10.0, 0.0, 0.25, 20.0, 1.0);
    points.push([3.0, 3.0, 0.5]);
    assert!(group(&points, &GroupShape::default()).is_empty());
}

// --- far off: a side at a glance (TODO 0.8 row 5a) -------------------------------------

/// The Python's grouping: `gap` alone, along the line of sight too.
fn gap_alone() -> GroupShape {
    GroupShape {
        graze: PI / 2.0,
        ..GroupShape::default()
    }
}

/// What the roof lidar sees of a parked car (Ravensim's, 2.1 x 1.0 m) beside the road,
/// the viewer at (`viewer_x`, 0) in odom looking along x: its near end, 1.0 m across at
/// x 31.25, and its side along y -2.1 from x 31.25 to 33.35, hit only where a beam lands
/// (0.2° apart round, fixed to the viewer, which drives straight along x). The cubes in
/// base_link, two rings each (0.2 m and 1.1 m up): `pixi run perception`'s car 3.
fn parked_car_seen_from(viewer_x: f64) -> Vec<[f64; 3]> {
    let (near, far, side) = (31.25, 33.35, -2.1);
    let mut out = Vec::new();
    for k in 0..=10 {
        let y = side - 0.1 * f64::from(k);
        out.extend([[near - viewer_x, y, 0.2], [near - viewer_x, y, 1.1]]);
    }
    let step = 0.2_f64.to_radians();
    for k in 1..2000 {
        let x = viewer_x + -side / (f64::from(k) * step).tan();
        if x > near && x <= far {
            out.extend([[x - viewer_x, side, 0.2], [x - viewer_x, side, 1.1]]);
        }
    }
    out
}

#[test]
fn a_side_seen_at_a_glance_stays_one_group() {
    // 25-30 m off, a beam on the side every 0.8-1.5 m: with `gap` alone it fell apart.
    for viewer_x in [2.0, 5.0, 8.0] {
        let points = parked_car_seen_from(viewer_x);
        let found = group(&points, &GroupShape::default());
        assert_eq!(found.len(), 1, "from x {viewer_x}: {found:?}");
        // More than the end alone (0.25 m deep): the side's hits are in it.
        assert!(found[0].length > 0.75, "from x {viewer_x}: {found:?}");
    }
    let apart = group(&parked_car_seen_from(5.0), &gap_alone());
    assert!(apart.len() > 1, "{apart:?}");
}

#[test]
fn far_off_a_person_beside_a_car_stays_apart() {
    // 25 m ahead, 1 m apart across the line of sight: two things, as with `gap` alone.
    let points = [
        cubes(25.0, 0.0, 2.0, 1.0, 1.5),
        cubes(25.0, 1.75, 0.5, 0.5, 1.7),
    ]
    .concat();
    assert_eq!(group(&points, &GroupShape::default()).len(), 2);
    // Near, the gap is `gap`: 0.8 m along the line of sight is two things.
    let near = [
        cubes(5.0, 0.0, 0.5, 0.5, 1.0),
        cubes(6.3, 0.0, 0.5, 0.5, 1.0),
    ]
    .concat();
    assert_eq!(group(&near, &GroupShape::default()).len(), 2);
    // Far, the same 0.8 m along it is one: the beams there land further apart.
    let far = [
        cubes(25.0, 0.0, 0.5, 0.5, 1.0),
        cubes(26.3, 0.0, 0.5, 0.5, 1.0),
    ]
    .concat();
    assert_eq!(group(&far, &GroupShape::default()).len(), 1);
}

#[test]
fn the_reach_along_the_line_of_sight_grows_with_the_range() {
    let shape = GroupShape::default();
    assert!(close(shape.along_sight(5.0), shape.gap, 1e-12));
    let at_25 = shape.along_sight(25.0);
    assert!(at_25 > 1.3 && at_25 < 1.5, "{at_25}");
    assert!(close(shape.along_sight(1000.0), shape.max_reach, 1e-12));
    assert!(close(gap_alone().along_sight(25.0), shape.gap, 1e-12));
    // Symmetric: a pair joins the same either way round.
    let (a, b) = ([25.0, 1.0, 0.5], [26.2, 1.1, 0.5]);
    assert!(shape.joins(a, b) && shape.joins(b, a));
}

/// The things moving `speed` m/s or more at any look, driving past `look(viewer_x)` at
/// 1.5 m/s from x 0 to 10, 10 looks a second, grouped by `shape`.
fn moving_while_passing(
    shape: &GroupShape,
    look: impl Fn(f64, f64) -> Vec<[f64; 3]>,
    speed: f64,
) -> Vec<(f64, u32)> {
    let mut tracker = Tracker::default();
    let mut out = Vec::new();
    for k in 0..=66 {
        let t = 0.1 * f64::from(k);
        let viewer_x = 1.5 * t;
        let pose = Pose2 {
            x: viewer_x,
            y: 0.0,
            yaw: 0.0,
        };
        let groups = to_frame(&group(&look(viewer_x, t), shape), pose);
        tracker.step(t, &groups, [viewer_x, 0.0]);
        out.extend(
            tracker
                .at(t)
                .iter()
                .filter(|th| th.x[2].hypot(th.x[3]) >= speed)
                .map(|th| (t, th.id)),
        );
    }
    out
}

#[test]
fn a_parked_cars_side_is_never_a_thing_moving() {
    // 19 Dec, pixi run perception: 1-2 cube pieces of the side, hit in a new place each
    // look, were tracked moving 1-5 m/s for under a second, 4-8 times a run. Counted as
    // the score counts (`perception_score.py`): moving in 3 looks or more. (One look may
    // still: the side's last hit slides with the viewer, so the first three looks' middles
    // move 0.75 m/s before the tracker holds the near end.)
    let look = |viewer_x: f64, _t: f64| parked_car_seen_from(viewer_x);
    let in_3_looks = |moving: Vec<(f64, u32)>| {
        let mut ids: Vec<u32> = moving.iter().map(|(_, id)| *id).collect();
        ids.sort_unstable();
        let mut counted: Vec<u32> = ids.clone();
        counted.dedup();
        counted.retain(|id| ids.iter().filter(|i| *i == id).count() >= 3);
        counted
    };
    let ours = in_3_looks(moving_while_passing(&GroupShape::default(), look, 0.5));
    assert!(ours.is_empty(), "{ours:?}");
    // With `gap` alone the pieces move: the fault this guards.
    assert!(!in_3_looks(moving_while_passing(&gap_alone(), look, 0.5)).is_empty());
}

#[test]
fn a_walker_far_off_is_found_moving_as_soon_as_before() {
    // A person 25-35 m ahead crossing at 1.4 m/s, and the parked car beside the road:
    // the walker is moving 1 m/s or more on the same look as with `gap` alone.
    let look = |viewer_x: f64, t: f64| {
        let mut points = parked_car_seen_from(viewer_x);
        let walker = cubes(36.0 - viewer_x, -4.0 + 1.4 * t, 0.5, 0.5, 1.7);
        points.extend(walker);
        points
    };
    let first = |shape: &GroupShape| {
        moving_while_passing(shape, look, 1.0)
            .first()
            .map(|(t, _)| *t)
    };
    let (ours, before) = (first(&GroupShape::default()), first(&gap_alone()));
    assert!(ours.is_some(), "never found moving");
    assert!(ours <= before, "ours {ours:?}, gap alone {before:?}");
}

#[test]
fn nothing_and_nans_give_nothing() {
    let shape = GroupShape::default();
    assert!(group(&[], &shape).is_empty());
    assert!(group(&[[f64::NAN, 0.0, 0.5], [1.0, f64::INFINITY, 0.5]], &shape).is_empty());
}

#[test]
fn to_frame_turns_the_middle_and_the_outline() {
    let g = Group {
        x: 2.0,
        y: 0.0,
        length: 2.0,
        width: 1.0,
        height: 1.0,
        cubes: 4,
    };
    let moved = to_frame(
        &[g],
        Pose2 {
            x: 10.0,
            y: 5.0,
            yaw: PI / 2.0,
        },
    )[0];
    assert!(close(moved.x, 10.0, 1e-12) && close(moved.y, 7.0, 1e-12));
    assert!(close(moved.length, 1.0, 1e-12) && close(moved.width, 2.0, 1e-12));
}

// --- the filter -------------------------------------------------------------------------

#[test]
fn predict_moves_on_its_speed_and_grows_the_doubt() {
    let (x, p) = predict(
        &Vector4::new(0.0, 0.0, 1.0, -2.0),
        &(Matrix4::identity() * 0.01),
        0.5,
        1.0,
    );
    assert_eq!(x, Vector4::new(0.5, -1.0, 1.0, -2.0));
    assert!(p[(0, 0)] > 0.01 && p[(2, 2)] > 0.01);
}

#[test]
fn a_moving_thing_gets_its_speed() {
    let mut rng = Rng(1);
    let mut tracker = Tracker::default();
    for k in 0..40 {
        let t = f64::from(k) * 0.1;
        let (nx, ny) = (rng.normal(0.1), rng.normal(0.1));
        tracker.step(t, &[seen(5.0 + 1.2 * t + nx, -1.0 + 0.4 * t + ny)], HERE);
    }
    let things = tracker.at(3.9);
    assert_eq!(things.len(), 1);
    let thing = &things[0];
    assert!(
        close(thing.x[2], 1.2, 0.15) && close(thing.x[3], 0.4, 0.15),
        "{:?}",
        thing.x
    );
    assert_eq!(
        (thing.id, thing.seen, thing.kind.as_str()),
        (1, 40, UNKNOWN)
    );
    let later = &tracker.at(4.4)[0];
    assert!(close(later.x[0] - thing.x[0], 0.6, 0.1));
}

#[test]
fn two_things_keep_their_ids() {
    let mut tracker = Tracker::default();
    for k in 0..30 {
        let t = f64::from(k) * 0.1;
        tracker.step(t, &[seen(10.0 - t, 2.0), seen(10.0 + t, -2.0)], HERE);
    }
    let things: HashMap<u32, _> = tracker.at(2.9).into_iter().map(|t| (t.id, t)).collect();
    assert_eq!(things.len(), 2);
    assert!(close(things[&1].x[1], 2.0, 0.1));
    assert!(close(things[&1].x[2], -1.0, 0.15));
    assert!(close(things[&2].x[2], 1.0, 0.15));
}

#[test]
fn a_flash_is_never_listed_and_soon_forgotten() {
    let mut tracker = Tracker::default();
    tracker.step(0.0, &[seen(5.0, 0.0)], HERE);
    assert!(tracker.at(0.0).is_empty());
    tracker.step(0.5, &[], HERE);
    assert!(tracker.tracks.is_empty());
}

#[test]
fn memory_far_away_lasts_keep_and_in_the_blind_zone_longer() {
    let mut tracker = Tracker::new(TrackerShape {
        keep: 3.0,
        keep_blind: 30.0,
        blind_range: 4.0,
        ..TrackerShape::default()
    });
    for k in 0..10 {
        tracker.step(f64::from(k) * 0.1, &[seen(2.0, 0.0), seen(15.0, 5.0)], HERE);
    }
    for k in 10..60 {
        tracker.step(f64::from(k) * 0.1, &[], HERE);
    }
    let left = tracker.at(5.9);
    assert_eq!(left.len(), 1);
    assert!(left[0].coasting);
    assert!(close(left[0].x[0], 2.0, 0.05) && close(left[0].x[1], 0.0, 0.05));
    tracker.expire(32.0, HERE);
    assert!(tracker.tracks.is_empty());
}

#[test]
fn a_coasting_mover_keeps_moving() {
    let mut tracker = Tracker::default();
    for k in 0..30 {
        let t = f64::from(k) * 0.1;
        tracker.step(t, &[seen(10.0 + 2.0 * t, 0.0)], HERE);
    }
    tracker.step(3.5, &[], HERE);
    let thing = &tracker.at(4.0)[0];
    assert!(thing.coasting);
    assert!(close(thing.x[0], 18.0, 0.3));
}

#[test]
fn a_speed_from_a_few_looks_is_not_kept_unseen() {
    // 17 Dec, pixi run perception: a piece of a parked car's roof, 2 cubes, slid 0.1 m a
    // look as more of the car came into view, then joined the car's own group. Its speed
    // (about 1 m/s, doubt 1 m/s) is not told apart from standing still: unseen, it stops.
    let mut tracker = Tracker::default();
    for k in 0..3 {
        tracker.step(
            0.1 * f64::from(k),
            &[seen(10.0 - 0.1 * f64::from(k), 0.0)],
            HERE,
        );
    }
    let piece = &tracker.tracks[0];
    assert!(piece.x[2] < -0.5 && !piece.speed_sure, "{:?}", piece.x);
    tracker.step(0.3, &[], HERE);
    let missed = tracker.tracks[0].x[0];
    tracker.step(1.0, &[], HERE);
    let piece = &tracker.at(3.0)[0];
    assert!(piece.coasting && piece.x[2] == 0.0 && piece.x[3] == 0.0);
    assert!(close(piece.x[0], missed, 1e-12) && close(missed, 9.8, 0.1));
}

#[test]
fn a_mover_followed_briefly_is_forgotten_soon() {
    // The same piece, sliding 0.25 m a look (2.5 m/s, sure after 4 looks over 0.3 s):
    // before, it went on 3 s unseen, 7 m through the lot. Now 0.3 s at most.
    let mut tracker = Tracker::default();
    for k in 0..4 {
        tracker.step(
            0.1 * f64::from(k),
            &[seen(10.0 - 0.25 * f64::from(k), 0.0)],
            HERE,
        );
    }
    assert!(tracker.tracks[0].speed_sure, "{:?}", tracker.tracks[0].x);
    tracker.step(0.5, &[], HERE);
    assert_eq!(tracker.at(0.5).len(), 1);
    tracker.step(0.7, &[], HERE);
    assert!(tracker.tracks.is_empty());
    // A parked thing seen as briefly keeps the whole `keep`.
    let mut tracker = Tracker::default();
    for k in 0..4 {
        tracker.step(0.1 * f64::from(k), &[seen(10.0, 0.0)], HERE);
    }
    tracker.step(3.2, &[], HERE);
    assert_eq!(tracker.at(3.2).len(), 1);
}

#[test]
fn an_older_cloud_is_dropped() {
    let mut tracker = Tracker::default();
    tracker.step(1.0, &[seen(5.0, 0.0)], HERE);
    tracker.step(0.9, &[seen(50.0, 0.0)], HERE);
    assert_eq!(tracker.tracks.len(), 1);
    assert_eq!(tracker.time, Some(1.0));
}

// --- the radar --------------------------------------------------------------------------

#[test]
fn ground_radial_speed_takes_the_car_off() {
    assert!(close(
        ground_radial_speed(-2.0, [1.0, 0.0], [2.0, 0.0]),
        0.0,
        1e-12
    ));
    let ray = [0.5, 3.0_f64.sqrt() / 2.0];
    assert!(close(
        ground_radial_speed(-1.0, ray, [2.0, 0.0]),
        0.0,
        1e-12
    ));
}

#[test]
fn radar_speeds_up_a_new_things_speed() {
    let (mut with_radar, mut without) = (Tracker::default(), Tracker::default());
    for k in 0..4 {
        let t = f64::from(k) * 0.1;
        for tracker in [&mut with_radar, &mut without] {
            tracker.step(t, &[seen(10.0 + 3.0 * t, 0.0)], HERE);
        }
        with_radar.radar(
            t,
            &[RadarCluster {
                x: 10.0 + 3.0 * t,
                y: 0.0,
                ray_x: 1.0,
                ray_y: 0.0,
                speed: 3.0,
            }],
        );
    }
    let (fast, slow) = (&with_radar.at(0.3)[0], &without.at(0.3)[0]);
    assert!(fast.radar && !slow.radar);
    assert!((fast.x[2] - 3.0).abs() < (slow.x[2] - 3.0).abs());
    assert!(close(fast.x[2], 3.0, 0.2));
}

#[test]
fn the_naming_hook() {
    let mut tracker = Tracker::default();
    for k in 0..3 {
        tracker.step(f64::from(k) * 0.1, &[seen(5.0, 0.0)], HERE);
        tracker.rename(|t| if t.height < 2.0 { "person" } else { UNKNOWN }.to_string());
    }
    assert_eq!(tracker.at(0.2)[0].kind, "person");
}

#[test]
fn radar_clusters_are_their_points_middles_in_odom() {
    let p = |x, y, velocity, cluster| RadarPoint {
        x,
        y,
        velocity,
        cluster,
    };
    let points = [
        p(10.0, 1.0, -2.0, 4.0),
        p(10.0, -1.0, -2.0, 4.0),
        p(0.01, 0.0, 0.0, 1.0), // on the radar: no ray
        p(f64::NAN, 0.0, 0.0, 2.0),
    ];
    let radar = Pose2 {
        x: 1.0,
        y: 2.0,
        yaw: PI / 2.0,
    };
    let found = clusters(&points, radar, [0.0, 2.0]);
    assert_eq!(found.len(), 1);
    let c = found[0];
    assert!(close(c.x, 1.0, 1e-12) && close(c.y, 12.0, 1e-12));
    assert!(close(c.ray_x, 0.0, 1e-12) && close(c.ray_y, 1.0, 1e-12));
    assert!(close(c.speed, 0.0, 1e-12)); // the car's 2 m/s along the ray taken off
}

/// The ids that moved 0.3 m/s or more for 1.5 s on end (the behaviour's hold).
fn held_tracks(tracker: &mut Tracker, frames: &[(f64, Vec<Group>, [f64; 2])]) -> HashSet<u32> {
    let mut since: HashMap<u32, f64> = HashMap::new();
    let mut held = HashSet::new();
    for (now, groups, car) in frames {
        tracker.step(*now, groups, *car);
        for t in tracker.at(*now) {
            if t.x[2].hypot(t.x[3]) >= 0.3 {
                if now - *since.entry(t.id).or_insert(*now) >= 1.5 {
                    held.insert(t.id);
                }
            } else {
                since.remove(&t.id);
            }
        }
    }
    held
}

#[test]
fn a_row_of_thin_posts_never_moves() {
    // TODO 222: posts 1.5 m apart, each missed a third of the time, the car passing at
    // 2 m/s. The gates keep each post still.
    for seed in 1..=10 {
        let mut rng = Rng(seed * 7919);
        let posts: Vec<(f64, f64)> = (0..12).map(|i| (5.0 + 1.5 * f64::from(i), 4.0)).collect();
        let frames: Vec<_> = (0..200)
            .map(|k| {
                let (now, car) = (0.1 * f64::from(k), [0.2 * f64::from(k) - 5.0, 0.0]);
                let groups = posts
                    .iter()
                    .filter_map(|&(px, py)| {
                        let g = Group {
                            x: px + rng.uniform(-0.15, 0.15),
                            y: py + rng.uniform(-0.15, 0.15),
                            length: 0.25 + if rng.next() < 0.5 { 0.0 } else { 0.25 },
                            width: 0.25 + if rng.next() < 0.5 { 0.0 } else { 0.25 },
                            height: 1.0,
                            cubes: 2,
                        };
                        let near = (px - car[0]).hypot(py - car[1]) <= 25.0;
                        (near && rng.next() > 0.35).then_some(g)
                    })
                    .collect();
                (now, groups, car)
            })
            .collect();
        assert!(
            held_tracks(&mut Tracker::default(), &frames).is_empty(),
            "seed {seed}"
        );
    }
}

#[test]
fn a_walker_and_a_car_still_get_their_speed() {
    let mut rng = Rng(5);
    let frames: Vec<_> = (0..60)
        .map(|k| {
            let now = 0.1 * f64::from(k);
            let mut groups = Vec::new();
            if rng.next() > 0.3 {
                groups.push(Group {
                    x: 10.0,
                    y: -5.0 + 1.4 * now,
                    length: 0.5,
                    width: 0.5,
                    height: 1.7,
                    cubes: 4,
                });
            }
            if rng.next() > 0.3 {
                groups.push(Group {
                    x: -20.0 + 8.0 * now,
                    y: 8.0,
                    length: 4.5,
                    width: 2.0,
                    height: 1.5,
                    cubes: 30,
                });
            }
            (now, groups, HERE)
        })
        .collect();
    let mut tracker = Tracker::default();
    assert_eq!(held_tracks(&mut tracker, &frames).len(), 2);
    let mut speeds: Vec<f64> = tracker
        .at(6.0)
        .iter()
        .map(|t| t.x[2].hypot(t.x[3]))
        .collect();
    speeds.sort_by(f64::total_cmp);
    assert!(close(speeds[0], 1.4, 0.3) && close(speeds[1], 8.0, 0.3));
}

/// A wall along x seen from a car driving beside it at 1.5 m/s: its near end held at
/// x = 0, the far end coming into view a little more each look (a cube now and then).
fn wall_coming_into_view() -> Vec<(f64, Vec<Group>, [f64; 2])> {
    (0..40)
        .map(|k| {
            let now = 0.1 * f64::from(k);
            let length = 1.0 + 0.25 * (0.6 * f64::from(k)).floor();
            let wall = Group {
                x: length / 2.0,
                y: 4.0,
                length,
                width: 0.5,
                height: 2.0,
                cubes: 8 + k as usize,
            };
            (now, vec![wall], [1.5 * now, 0.0])
        })
        .collect()
}

#[test]
fn a_wall_coming_into_view_gets_no_speed() {
    // 19 Dec: a long wall's thing moved along itself as more of it was seen.
    let frames = wall_coming_into_view();
    let mut tracker = Tracker::default();
    held_tracks(&mut tracker, &frames);
    let wall = &tracker.at(3.9)[0];
    assert!(wall.x[2].hypot(wall.x[3]) < 0.1, "speed {:?}", wall.x);
    // Its box still covers what was seen, from the end that held.
    assert!(close(wall.x[0] - wall.length / 2.0, 0.0, 0.15));
    assert!(wall.length > 5.0);
    // The group's middle measured instead: the middle slides 0.75 m/s and is learnt.
    let mut before = Tracker::new(TrackerShape {
        grow_slack: f64::INFINITY,
        ..TrackerShape::default()
    });
    held_tracks(&mut before, &frames);
    let slid = &before.at(3.9)[0];
    assert!(slid.x[2] > 0.5, "speed {:?}", slid.x);
    // Driven the other way, the far end going out of view: no speed either.
    let mut leaving: Vec<_> = frames.iter().rev().cloned().collect();
    for (k, frame) in leaving.iter_mut().enumerate() {
        frame.0 = 0.1 * k as f64;
    }
    let mut tracker = Tracker::default();
    held_tracks(&mut tracker, &leaving);
    let wall = &tracker.at(3.9)[0];
    assert!(wall.x[2].hypot(wall.x[3]) < 0.1, "speed {:?}", wall.x);
}

#[test]
fn a_mover_growing_into_view_keeps_its_speed() {
    // A car driving off at 4 m/s along x, more of its side seen as it goes: 1.5 to 4.5 m.
    let frames: Vec<_> = (0..40)
        .map(|k| {
            let now = 0.1 * f64::from(k);
            let length = (1.5 + 0.25 * f64::from(k / 2)).min(4.5);
            let back = 4.0 * now;
            let car = Group {
                x: back + length / 2.0,
                y: 6.0,
                length,
                width: 1.8,
                height: 1.5,
                cubes: 30,
            };
            (now, vec![car], HERE)
        })
        .collect();
    let mut tracker = Tracker::default();
    held_tracks(&mut tracker, &frames);
    let car = &tracker.at(3.9)[0];
    assert!(close(car.x[2], 4.0, 0.4), "speed {:?}", car.x);
}

// --- a still thing as the lidar's cubes see it (22 Dec) ---------------------------------

/// The cubes `aav_voxels` would send of an upright box (odom: x from `x0` to `x1`, y from
/// `y0` to `y1`) seen from `viewer`: one ring 0.9 m up (the one that reaches a car's body
/// 30 m out), a beam every 0.2° round, each beam's first hit, then each 0.25 m cube of
/// base_link keeping its point nearest base_link. The cube grid rides with the car.
fn lidar_cubes(viewer: Pose2, [x0, x1, y0, y1]: [f64; 4]) -> Vec<[f64; 3]> {
    let (size, step) = (0.25, 0.2_f64.to_radians());
    let mut nearest: HashMap<(i64, i64), [f64; 3]> = HashMap::new();
    for k in -1800..1800 {
        let a = viewer.yaw + f64::from(k) * step;
        let (dy, dx) = a.sin_cos();
        // The slab test: where the ray is inside both x's and y's span.
        let span = |o: f64, d: f64, lo: f64, hi: f64| {
            if d.abs() < 1e-12 {
                if (lo..=hi).contains(&o) {
                    (f64::NEG_INFINITY, f64::INFINITY)
                } else {
                    (f64::INFINITY, f64::NEG_INFINITY)
                }
            } else {
                let (p, q) = ((lo - o) / d, (hi - o) / d);
                (p.min(q), p.max(q))
            }
        };
        let (ax, bx) = span(viewer.x, dx, x0, x1);
        let (ay, by) = span(viewer.y, dy, y0, y1);
        let (enter, leave) = (ax.max(ay), bx.min(by));
        if enter > leave || enter <= 0.0 {
            continue;
        }
        let (wx, wy) = (viewer.x + enter * dx, viewer.y + enter * dy);
        let (s, c) = viewer.yaw.sin_cos();
        let (rx, ry) = (wx - viewer.x, wy - viewer.y);
        let p = [c * rx + s * ry, -s * rx + c * ry, 0.9];
        let cell = ((p[0] / size).floor() as i64, (p[1] / size).floor() as i64);
        let entry = nearest.entry(cell).or_insert(p);
        if p[0].hypot(p[1]) < entry[0].hypot(entry[1]) {
            *entry = p;
        }
    }
    let mut out: Vec<[f64; 3]> = nearest.into_values().collect();
    out.sort_by(|a, b| a[0].total_cmp(&b[0]).then(a[1].total_cmp(&b[1])));
    out
}

/// `pixi run perception`'s car 3 (2.1 x 1.0 m, parked on the right facing back), its
/// front end first seen 30 m out, the car driving at 1.4 m/s while it turns back onto the
/// course (12° right, 0.06 rad/s left): the course's frame as odom. Each look's groups
/// (odom) and the car's place, 10 looks a second for `seconds`, starting `ahead` m on.
fn car_3_coming_into_view(ahead: f64, seconds: f64) -> Vec<(f64, Vec<Group>, [f64; 2])> {
    let car_3 = [36.95, 39.05, 2.0, 3.0];
    (0..)
        .map(|k| 0.1 * f64::from(k))
        .take_while(|t| *t <= seconds)
        .map(|t| {
            let yaw = -0.217 + 0.06 * t;
            let heading = -0.217 + 0.03 * t;
            let along = ahead + 1.4 * t;
            let viewer = Pose2 {
                x: 6.9 + along * heading.cos(),
                y: 5.72 + along * heading.sin(),
                yaw,
            };
            let groups = to_frame(
                &group(&lidar_cubes(viewer, car_3), &GroupShape::default()),
                viewer,
            );
            (t, groups, [viewer.x, viewer.y])
        })
        .collect()
}

/// For each thing, the looks (s) it was listed moving `speed` m/s or more.
fn moving_looks(frames: &[(f64, Vec<Group>, [f64; 2])], speed: f64) -> HashMap<u32, Vec<f64>> {
    let mut tracker = Tracker::default();
    let mut out: HashMap<u32, Vec<f64>> = HashMap::new();
    for (now, groups, car) in frames {
        tracker.step(*now, groups, *car);
        for t in tracker.at(*now) {
            if t.x[2].hypot(t.x[3]) >= speed {
                out.entry(t.id).or_default().push(*now);
            }
        }
    }
    out
}

#[test]
fn a_parked_cars_end_far_off_is_never_listed_moving() {
    // 21-22 Dec, `pixi run perception`: car 3 first listed 30 m out moving 0.7-1.15 m/s,
    // falling under 0.5 in 3-4 looks (1 moving static in 2 runs of 3). Here, from 40
    // starts a hair apart, its outline jumps as the cube grid rides with the car and the
    // side's hits come and go: a new thing reads up to 1.1 m/s on its first 1-2 looks,
    // never on 3 (the score's rule). A guard; the live 3-4 looks need its recorded cubes.
    for k in 0..40 {
        let ahead = 0.05 * f64::from(k);
        let frames = car_3_coming_into_view(ahead, 3.0);
        let moving = moving_looks(&frames, 0.5);
        assert!(
            moving.values().all(|looks| looks.len() < 3),
            "from {ahead} m on: {moving:?}"
        );
    }
}

// --- the background ---------------------------------------------------------------------

/// A 20 × 20 m map at 0.25 m from (-10, -10): free, with a wall along x = 5.
fn lot() -> Background {
    let mut data = vec![0i8; 80 * 80];
    for row in 0..80 {
        data[row * 80 + 60] = 100;
    }
    Background::from_grid(&data, 80, 80, 0.25, [-10.0, -10.0], 0.25).unwrap()
}

const AT_ZERO: Pose2 = Pose2 {
    x: 0.0,
    y: 0.0,
    yaw: 0.0,
};

#[test]
fn a_cube_on_the_wall_drops_and_one_in_the_open_stays() {
    let kept = new_only(&[[5.1, 0.0, 1.0], [2.0, 0.0, 1.0]], AT_ZERO, &lot(), None);
    assert_eq!(kept, vec![[2.0, 0.0, 1.0]]);
}

#[test]
fn the_slack_takes_a_small_pose_error() {
    let bg = lot();
    assert!(new_only(&[[4.85, 3.0, 1.0]], AT_ZERO, &bg, None).is_empty());
    assert_eq!(new_only(&[[4.4, 3.0, 1.0]], AT_ZERO, &bg, None).len(), 1);
}

#[test]
fn the_car_pose_moves_the_cubes_onto_the_map() {
    let bg = lot();
    let cube = [[0.0, -2.1, 1.0]];
    let facing = |x| Pose2 {
        x,
        y: 0.0,
        yaw: PI / 2.0,
    };
    assert!(new_only(&cube, facing(3.0), &bg, None).is_empty());
    assert_eq!(new_only(&cube, facing(0.0), &bg, None).len(), 1);
}

#[test]
fn off_the_map_is_never_background() {
    let bg = lot();
    assert_eq!(new_only(&[[50.0, 50.0, 1.0]], AT_ZERO, &bg, None).len(), 1);
    assert!(new_only(&[], AT_ZERO, &bg, None).is_empty());
    assert!(Background::from_grid(&[0; 3], 2, 2, 0.25, [0.0, 0.0], 0.25).is_none());
}

#[test]
fn points_make_a_background_with_slack() {
    let wall: Vec<[f64; 2]> = (0..60).map(|i| [5.1, -3.0 + 0.1 * f64::from(i)]).collect();
    let bg = Background::from_points(&wall, [-10.0, -10.0], 20.0, 0.25, 0.25);
    let points = [
        [5.1, 0.0, 1.0],
        [4.85, 1.0, 1.0],
        [4.3, 0.0, 1.0],
        [5.1, 5.0, 1.0],
    ];
    let kept = new_only(&points, AT_ZERO, &bg, None);
    assert_eq!(kept, vec![[4.3, 0.0, 1.0], [5.1, 5.0, 1.0]]);
}

#[test]
fn walls_grow_by_a_square_of_reach_cells_to_the_edges() {
    // TODO 195: the growing goes row by row on many cores; the answer is the square
    // round each wall cell, checked here cell by cell on a random grid.
    let (w, h, reach) = (37, 23, 2_i64);
    let mut seed = 12_345_u64;
    let data: Vec<i8> = (0..w * h)
        .map(|_| {
            seed = seed.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1);
            if (seed >> 33).is_multiple_of(17) {
                100
            } else {
                0
            }
        })
        .collect();
    let bg = Background::from_grid(&data, w, h, 0.25, [0.0, 0.0], 0.5).expect("a grid");
    for r in 0..h as i64 {
        for c in 0..w as i64 {
            let want = (r - reach..=r + reach).any(|rr| {
                (c - reach..=c + reach).any(|cc| {
                    (0..h as i64).contains(&rr)
                        && (0..w as i64).contains(&cc)
                        && data[rr as usize * w + cc as usize] >= 65
                })
            });
            let (x, y) = (0.25 * (c as f64 + 0.5), 0.25 * (r as f64 + 0.5));
            assert_eq!(bg.on_map(x, y), want, "cell ({r}, {c})");
        }
    }
}

#[test]
fn below_drops_only_the_low_cubes_on_the_map() {
    let points = [[5.1, 0.0, 0.4], [5.1, 0.0, 1.2], [2.0, 0.0, 0.4]];
    let kept = new_only(&points, AT_ZERO, &lot(), Some(0.7));
    assert_eq!(kept, vec![[5.1, 0.0, 1.2], [2.0, 0.0, 0.4]]);
}

fn write_pcd(path: &std::path::Path, points: &[[f32; 3]]) {
    let header = format!(
        "# .PCD v0.7\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n\
         WIDTH {n}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {n}\nDATA binary\n",
        n = points.len()
    );
    let mut bytes = header.into_bytes();
    for p in points {
        for v in p {
            bytes.extend(v.to_le_bytes());
        }
    }
    fs::write(path, bytes).unwrap();
}

#[test]
fn chunks_load_round_the_car_and_again_in_a_new_chunk() {
    let top: PathBuf = std::env::temp_dir().join(format!("things-chunks-{}", std::process::id()));
    let _ = fs::remove_dir_all(&top);
    let folder = top.join("ndt");
    fs::create_dir_all(&folder).unwrap();
    fs::write(top.join("chunks.yaml"), "origin: [-64, -64]\nsize: 64\n").unwrap();
    // A wall in chunk (1, 1), a far wall in chunk (4, 1), and the ground.
    let mut near: Vec<[f32; 3]> = (0..20).map(|y| [10.0, y as f32, 1.0]).collect();
    near.push([30.0, 5.0, 0.0]);
    write_pcd(&folder.join("1_1.pcd"), &near);
    write_pcd(&folder.join("4_1.pcd"), &[[200.0, 5.0, 1.0]]);
    let mut chunks = ChunkBackground::open(&folder, 0.25, 0.3).unwrap();
    let points = [[10.0, 5.0, 1.0], [30.0, 5.0, 1.0], [200.0, 5.0, 1.0]];
    let kept = new_only(&points, AT_ZERO, chunks.update(5.0, 5.0).unwrap(), None);
    assert_eq!(kept, vec![[30.0, 5.0, 1.0], [200.0, 5.0, 1.0]]);
    chunks.update(20.0, 30.0).unwrap(); // the same chunk
    assert_eq!(chunks.loads, 1);
    let bg = chunks.update(170.0, 5.0).unwrap(); // chunk (3, 1)
    let kept = new_only(&points, AT_ZERO, bg, None);
    assert_eq!(chunks.loads, 2);
    assert_eq!(kept, vec![[10.0, 5.0, 1.0], [30.0, 5.0, 1.0]]);
    let _ = fs::remove_dir_all(&top);
}

#[cfg(unix)]
#[test]
fn chunks_through_the_link_keep_the_folder_they_opened() {
    // maps/campus/chunks is a link to the approved tiles (the map joiner): resolved once.
    let top: PathBuf =
        std::env::temp_dir().join(format!("things-chunks-link-{}", std::process::id()));
    let _ = fs::remove_dir_all(&top);
    for (name, x) in [("chunks-1", 10.0_f32), ("chunks-2", 30.0)] {
        fs::create_dir_all(top.join(name).join("ndt")).unwrap();
        fs::write(
            top.join(name).join("chunks.yaml"),
            "origin: [-64, -64]\nsize: 64\n",
        )
        .unwrap();
        let wall: Vec<[f32; 3]> = (0..20).map(|y| [x, y as f32, 1.0]).collect();
        write_pcd(&top.join(name).join("ndt/1_1.pcd"), &wall);
        write_pcd(
            &top.join(name).join("ndt/3_1.pcd"),
            &[[x + 128.0, 5.0, 1.0]],
        );
    }
    std::os::unix::fs::symlink("chunks-1", top.join("chunks")).unwrap();
    let mut chunks = ChunkBackground::open(&top.join("chunks/ndt"), 0.25, 0.3).unwrap();
    assert!(chunks.folder().ends_with("chunks-1/ndt"));
    chunks.update(5.0, 5.0).unwrap();
    // Approve moves the link while it runs; the next chunk still comes from chunks-1.
    fs::remove_file(top.join("chunks")).unwrap();
    std::os::unix::fs::symlink("chunks-2", top.join("chunks")).unwrap();
    let bg = chunks.update(170.0, 5.0).unwrap();
    let points = [[138.0, 5.0, 1.0], [158.0, 5.0, 1.0]];
    let kept = new_only(&points, AT_ZERO, bg, None);
    assert_eq!(
        kept,
        vec![[158.0, 5.0, 1.0]],
        "chunks-1's wall, not chunks-2's"
    );
    let _ = fs::remove_dir_all(&top);
}

// --- names ------------------------------------------------------------------------------

const LENS: Lens = Lens {
    fx: 500.0,
    fy: 500.0,
    cx: 320.0,
    cy: 240.0,
    width: 640,
    height: 480,
};
const FRONT: CameraMount = CameraMount {
    position: [1.75, 0.0, 1.55],
    rotation: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
    axes: Axes::Body,
};
const OPTICAL: CameraMount = CameraMount {
    position: [1.75, 0.0, 1.55],
    rotation: [[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]],
    axes: Axes::Optical,
};

fn box_seen(label: &str, area: [f64; 4]) -> Seen {
    Seen {
        label: label.to_string(),
        score: 0.8,
        area,
    }
}

#[test]
fn a_point_ahead_lands_where_the_pinhole_says() {
    let [u, v] = project(&LENS, &FRONT, [6.0, 0.0, 1.55]).unwrap();
    assert!(close(u, 320.0, 1e-9) && close(v, 240.0, 1e-9));
    assert!(project(&LENS, &FRONT, [6.0, 1.0, 1.55]).unwrap()[0] < 320.0);
    assert!(project(&LENS, &FRONT, [1.0, 0.0, 1.0]).is_none());
}

#[test]
fn an_optical_frame_projects_the_same() {
    for p in [[6.0, 0.5, 0.2], [10.0, -2.0, 1.0]] {
        let (a, b) = (
            project(&LENS, &OPTICAL, p).unwrap(),
            project(&LENS, &FRONT, p).unwrap(),
        );
        assert!(close(a[0], b[0], 1e-9) && close(a[1], b[1], 1e-9));
    }
    assert_eq!(Axes::of_frame("camera_optical_frame"), Axes::Optical);
    assert_eq!(Axes::of_frame("camera_left_link"), Axes::Body);
}

#[test]
fn a_person_ahead_is_named_by_the_box_round_them() {
    let person = thing_box(&LENS, &FRONT, &standing(6.0, 0.0, 0.5, 0.5, 1.8)).unwrap();
    let [u0, v0, u1, v1] = person;
    assert!(u0 < 320.0 && 320.0 < u1 && v0 < 240.0 && 240.0 < v1);
    let seen = [
        box_seen("car", [500.0, 300.0, 640.0, 480.0]),
        box_seen("person", [u0 + 3.0, v0 - 5.0, u1 + 2.0, v1 + 4.0]),
    ];
    assert_eq!(best_label(&person, &seen, 0.3, None), Some("person"));
    assert_eq!(best_label(&person, &seen[..1], 0.3, None), None);
}

#[test]
fn a_piece_too_small_for_a_car_is_never_named_one() {
    // 19 Dec: a 0.3 m piece behind a parked car, drawn from the road up, overlapped the
    // car's box (IoU over 0.3) and was named truck, then grown to a car's length.
    let piece = standing(12.0, 0.0, 0.3, 0.3, 1.25);
    let area = thing_box(&LENS, &FRONT, &piece).unwrap();
    let car = standing(12.0, 0.0, 1.0, 1.0, 1.7);
    for (label, still) in [("truck", true), ("car", false)] {
        let mut namer = Namer::default();
        let whole = thing_box(&LENS, &FRONT, &car).unwrap();
        let seen = vec![box_seen(label, area), box_seen(label, whole)];
        namer.set_camera(
            "front",
            Camera {
                lens: LENS,
                mount: FRONT,
                seen,
                stamp: 10.0,
            },
        );
        assert_eq!(namer.name(3, &piece, 10.1, still), UNKNOWN, "{label}");
        // A car-sized thing under its own box is named.
        assert_eq!(namer.name(4, &car, 10.1, still), label);
    }
}

#[test]
fn intersection_over_union() {
    assert!(close(
        iou(&[0.0, 0.0, 10.0, 10.0], &[0.0, 0.0, 10.0, 10.0]),
        1.0,
        1e-12
    ));
    assert!(close(
        iou(&[0.0, 0.0, 10.0, 10.0], &[5.0, 0.0, 15.0, 10.0]),
        1.0 / 3.0,
        1e-12
    ));
    assert_eq!(iou(&[0.0, 0.0, 1.0, 1.0], &[2.0, 2.0, 3.0, 3.0]), 0.0);
}

#[test]
fn a_name_is_held_a_while_then_let_go() {
    let mut namer = Namer::default();
    let area = thing_box(&LENS, &FRONT, &standing(6.0, 0.0, 0.5, 0.5, 1.8)).unwrap();
    namer.set_camera(
        "front",
        Camera {
            lens: LENS,
            mount: FRONT,
            seen: vec![box_seen("person", area)],
            stamp: 10.0,
        },
    );
    assert_eq!(
        namer.name(7, &standing(6.0, 0.0, 0.5, 0.5, 1.8), 10.1, false),
        "person"
    );
    assert_eq!(
        namer.name(7, &standing(6.0, 0.0, 0.5, 0.5, 1.8), 12.0, false),
        "person"
    );
    assert_eq!(
        namer.name(7, &standing(6.0, 0.0, 0.5, 0.5, 1.8), 13.5, false),
        UNKNOWN
    );
    assert_eq!(
        namer.name(8, &standing(6.0, 4.0, 0.5, 0.5, 1.8), 10.1, false),
        UNKNOWN
    );
}

#[test]
fn a_stop_sign_over_the_lidars_ceiling_is_named_on_its_bearing() {
    let pole = thing_box(&LENS, &FRONT, &standing(10.0, -2.0, 0.25, 0.25, 2.125)).unwrap();
    let corners: Vec<[f64; 2]> = [-0.375, 0.375]
        .iter()
        .flat_map(|dy| [1.6, 2.4].map(|z| project(&LENS, &FRONT, [10.0, -2.0 + dy, z]).unwrap()))
        .collect();
    let lo = |i: usize| corners.iter().map(|c| c[i]).fold(f64::INFINITY, f64::min);
    let hi = |i: usize| {
        corners
            .iter()
            .map(|c| c[i])
            .fold(f64::NEG_INFINITY, f64::max)
    };
    let plate = [lo(0), lo(1), hi(0), hi(1)];
    let seen = vec![box_seen("stop sign", plate)];
    assert!(iou(&pole, &plate) < 0.3);
    assert_eq!(best_label(&pole, &seen, 0.3, None), None);
    assert_eq!(best_label(&pole, &seen, 0.3, Some(0.5)), Some("stop sign"));
    let mut namer = Namer::default();
    namer.set_camera(
        "front",
        Camera {
            lens: LENS,
            mount: FRONT,
            seen,
            stamp: 10.0,
        },
    );
    assert_eq!(
        namer.name(1, &standing(10.0, -2.0, 0.25, 0.25, 2.125), 10.1, false),
        "stop sign"
    );
    assert_eq!(
        namer.name(2, &standing(10.0, -2.0, 0.25, 0.25, 1.5), 10.1, false),
        UNKNOWN
    );
    assert_eq!(
        namer.name(3, &standing(10.0, 1.0, 0.25, 0.25, 2.125), 10.1, false),
        UNKNOWN
    );
}

#[test]
fn a_lens_needs_its_focal_lengths() {
    let k = [343.0, 0.0, 320.0, 0.0, 343.0, 180.0, 0.0, 0.0, 1.0];
    assert_eq!(Lens::from_k(&k, 640, 360).unwrap().cy, 180.0);
    assert!(Lens::from_k(&[0.0; 9], 640, 360).is_none());
}

// --- clouds waiting for TF --------------------------------------------------------------

const WAIT: WaitShape = WaitShape {
    tolerance: 0.1,
    max_wait: 1.5,
    size: 3,
};

fn look(found: bool, newest: Option<f64>) -> Look {
    Look { found, newest }
}

#[test]
fn a_cloud_with_its_transform_is_used_at_its_stamp() {
    assert_eq!(decide(10.0, look(true, None), 10.0, &WAIT), Step::AtStamp);
}

#[test]
fn a_hair_newer_than_tf_uses_the_newest_transform() {
    assert_eq!(
        decide(10.05, look(false, Some(10.0)), 10.05, &WAIT),
        Step::Newest
    );
}

#[test]
fn the_seen_warning_waits_then_drops() {
    let l = look(false, Some(90.32));
    assert_eq!(decide(91.5, l, 91.5, &WAIT), Step::Wait);
    assert_eq!(decide(91.5, l, 92.9, &WAIT), Step::Wait);
    assert_eq!(decide(91.5, l, 93.1, &WAIT), Step::Drop);
}

#[test]
fn no_transform_yet_waits_then_drops() {
    assert_eq!(decide(5.0, look(false, None), 5.5, &WAIT), Step::Wait);
    assert_eq!(decide(5.0, look(false, None), 7.0, &WAIT), Step::Drop);
}

#[test]
fn older_than_the_buffer_is_dropped_at_once() {
    assert_eq!(
        decide(1.0, look(false, Some(20.0)), 20.0, &WAIT),
        Step::Drop
    );
}

#[test]
fn clouds_come_out_oldest_first_once_tf_catches_up() {
    let mut waiting = Waiting::new(WAIT);
    for stamp in [1.0, 1.1, 1.2] {
        waiting.add(stamp, format!("cloud {stamp}"));
    }
    let tf = |until: f64| move |stamp: f64, _: &String| look(stamp <= until, Some(until));
    assert!(waiting.take(tf(0.5), 1.2).is_empty());
    assert_eq!(waiting.len(), 3);
    let ready = waiting.take(tf(1.1), 1.3);
    assert_eq!(
        ready,
        vec![
            ("cloud 1".to_string(), Step::AtStamp),
            ("cloud 1.1".to_string(), Step::AtStamp),
            ("cloud 1.2".to_string(), Step::Newest),
        ]
    );
    assert!(waiting.is_empty() && waiting.dropped == 0);
}

#[test]
fn a_full_queue_drops_its_oldest_and_counts() {
    let mut waiting = Waiting::new(WAIT);
    for stamp in [1.0, 1.1, 1.2, 1.3] {
        waiting.add(stamp, stamp);
    }
    assert_eq!(waiting.stamps().collect::<Vec<_>>(), vec![1.1, 1.2, 1.3]);
    assert_eq!(waiting.dropped, 1);
}

#[test]
fn a_stale_cloud_is_dropped_and_the_next_still_waits() {
    let mut waiting = Waiting::new(WAIT);
    waiting.add(1.0, "old");
    waiting.add(2.5, "new");
    let ready = waiting.take(|_, _| look(false, Some(0.0)), 2.6);
    assert!(ready.is_empty() && waiting.dropped == 1);
    assert_eq!(waiting.stamps().collect::<Vec<_>>(), vec![2.5]);
}

// --- looks ------------------------------------------------------------------------------

#[test]
fn an_unknown_thing_shows_only_its_id() {
    assert_eq!(looks::caption(4, "unknown", 1.0, 0.0, true), "4 1.0 m/s R");
    assert_eq!(looks::caption(4, "", 0.0, 0.0, false), "4 0.0 m/s");
}

#[test]
fn a_named_thing_shows_its_name_first() {
    assert_eq!(
        looks::caption(3, "person", 0.6, 0.8, false),
        "person 3 1.0 m/s"
    );
    assert_eq!(
        looks::caption(7, "stop sign", 0.0, 0.0, false),
        "stop sign 7 0.0 m/s"
    );
}

#[test]
fn each_kind_has_its_colour() {
    assert_eq!(looks::colour("person", false), looks::PERSON);
    assert_eq!(looks::colour("Stop Sign", false), looks::STOP_SIGN);
    for v in looks::VEHICLES {
        assert_eq!(looks::colour(v, false), looks::VEHICLE);
    }
    assert_eq!(looks::colour("bicycle", false), looks::OTHER);
    assert_eq!(looks::colour("unknown", false), looks::UNNAMED);
    assert_eq!(looks::colour("", false), looks::UNNAMED);
    assert_eq!(looks::colour("person", true), looks::COASTING);
}

// --- numpy's sum ------------------------------------------------------------------------

#[test]
fn the_pairwise_sum_adds_as_numpy_does() {
    // Few: one after the other. Many: eight running sums, then the rest.
    assert_eq!(pairwise_sum(&[]), -0.0);
    assert_eq!(pairwise_sum(&[1.0, 2.0, 3.0]), 6.0);
    let many: Vec<f64> = (0..300).map(|i| f64::from(i) * 0.1).collect();
    assert!(close(pairwise_sum(&many), 4485.0, 1e-9));
}

#[test]
fn a_weak_vehicle_box_names_a_still_thing_but_never_a_moving_one() {
    let mut namer = Namer::default();
    let thing = standing(12.0, 0.0, 4.0, 1.8, 1.5);
    let area = thing_box(&LENS, &FRONT, &thing).unwrap();
    let weak = |label: &str, score: f64| Seen {
        label: label.to_string(),
        score,
        area,
    };
    let at = |namer: &mut Namer, seen: Vec<Seen>| {
        namer.set_camera(
            "front",
            Camera {
                lens: LENS,
                mount: FRONT,
                seen,
                stamp: 10.0,
            },
        );
    };
    // 14 Dec: Ravensim's parked car scores 0.5 or less as a truck.
    at(&mut namer, vec![weak("truck", 0.4)]);
    assert_eq!(namer.name(1, &thing, 10.1, true), "truck");
    assert_eq!(namer.name(2, &thing, 10.1, false), UNKNOWN);
    // Too weak, or not a vehicle: nothing.
    at(&mut namer, vec![weak("truck", 0.2), weak("person", 0.4)]);
    assert_eq!(namer.name(3, &thing, 10.1, true), UNKNOWN);
    // Strong boxes name anything, still or not.
    at(&mut namer, vec![weak("person", 0.6)]);
    assert_eq!(namer.name(4, &thing, 10.1, false), "person");
}

// --- a parked car's name, 17 Dec ------------------------------------------------------

/// The front camera's newest boxes, at 10 s.
fn boxes_at(namer: &mut Namer, seen: Vec<Seen>) {
    namer.set_camera(
        "front",
        Camera {
            lens: LENS,
            mount: FRONT,
            seen,
            stamp: 10.0,
        },
    );
}

fn truck(area: [f64; 4]) -> Seen {
    Seen {
        label: "truck".to_string(),
        score: 0.4,
        area,
    }
}

fn place(x: f64, y: f64, length: f64, width: f64) -> Option<Place> {
    Some(Place {
        x,
        y,
        length,
        width,
    })
}

#[test]
fn a_box_along_odom_is_turned_into_base_link() {
    // A 4 x 1 box turned a quarter is a 1 x 4 box.
    let mut turned = standing(10.0, 0.0, 4.0, 1.0, 1.5);
    turned.yaw = PI / 2.0;
    let a = thing_box(&LENS, &FRONT, &turned).unwrap();
    let b = thing_box(&LENS, &FRONT, &standing(10.0, 0.0, 1.0, 4.0, 1.5)).unwrap();
    for (p, q) in a.iter().zip(&b) {
        assert!(close(*p, *q, 1e-9), "{a:?} {b:?}");
    }
}

#[test]
fn a_vehicle_box_names_a_still_car_sized_thing_on_its_bearing() {
    // The parked car 9 m ahead, 3 m right: the lidar has its near corner, the camera's box
    // is the whole car, wider and lower than it, the IoU under 0.3.
    let face = standing(9.0, -3.0, 2.6, 1.8, 1.8);
    let area = thing_box(&LENS, &FRONT, &face).unwrap();
    let (w, h) = (area[2] - area[0], area[3] - area[1]);
    let whole = [area[0], area[1] + 0.4 * h, area[2] + 2.0 * w, area[3]];
    assert!(iou(&area, &whole) < 0.3);
    assert!(side_overlap(&area, &whole) >= 0.5);
    let mut namer = Namer::default();
    boxes_at(&mut namer, vec![truck(whole)]);
    assert_eq!(namer.name(1, &face, 10.1, true), "truck");
    // Moving: the strict IoU only.
    assert_eq!(namer.name(2, &face, 10.1, false), UNKNOWN);
    // A person's size, still: the strict IoU only.
    let post = standing(9.0, -3.0, 0.5, 0.5, 1.8);
    let small = thing_box(&LENS, &FRONT, &post).unwrap();
    boxes_at(
        &mut namer,
        vec![truck([
            small[0],
            small[1] + 0.4 * (small[3] - small[1]),
            small[2] + 2.0 * (small[2] - small[0]),
            small[3],
        ])],
    );
    assert_eq!(namer.name(3, &post, 10.1, true), UNKNOWN);
    assert!(post.length.max(post.width) < CAR_SIZED);
}

#[test]
fn a_still_things_name_is_kept_longer_than_a_moving_ones() {
    let thing = standing(12.0, 0.0, 0.5, 1.8, 1.5);
    let area = thing_box(&LENS, &FRONT, &thing).unwrap();
    let mut namer = Namer::default();
    boxes_at(&mut namer, vec![truck(area)]);
    assert_eq!(namer.name(1, &thing, 10.1, true), "truck");
    boxes_at(&mut namer, vec![]);
    // Unseen: a still thing keeps it `still_hold` s, a moving one `hold`.
    assert_eq!(namer.name(1, &thing, 39.0, true), "truck");
    // Still when named: its box growing (a seeming speed) does not shorten the hold.
    assert_eq!(namer.name(1, &thing, 39.5, false), "truck");
    assert_eq!(namer.name(1, &thing, 40.2, true), UNKNOWN);
    boxes_at(
        &mut namer,
        vec![Seen {
            label: "car".to_string(),
            score: 0.8,
            area,
        }],
    );
    assert_eq!(namer.name(2, &thing, 10.1, false), "car");
    boxes_at(&mut namer, vec![]);
    assert_eq!(namer.name(2, &thing, 13.0, false), "car");
    assert_eq!(namer.name(2, &thing, 13.2, false), UNKNOWN);
}

#[test]
fn a_new_thing_where_a_named_parked_car_was_takes_its_name() {
    // The tracker's thing 3 was the car's back (0.4 x 1.1 in odom); near it, the lidar
    // sees its side too and the tracker starts thing 6 (2.6 x 1.8): no camera box now.
    let back = standing(15.0, 0.0, 0.4, 1.1, 1.4);
    let area = thing_box(&LENS, &FRONT, &back).unwrap();
    let mut namer = Namer::default();
    boxes_at(&mut namer, vec![truck(area)]);
    assert_eq!(
        namer.name_at(3, &back, place(115.0, 0.0, 0.4, 1.1), 10.1, true),
        "truck"
    );
    boxes_at(&mut namer, vec![]);
    let side = standing(7.0, -1.0, 2.6, 1.8, 1.8);
    assert_eq!(
        namer.name_at(6, &side, place(116.0, -0.3, 2.6, 1.8), 18.0, true),
        "truck"
    );
    // It keeps the camera's time: gone `still_hold` s after the last box.
    assert_eq!(
        namer.name_at(6, &side, place(116.0, -0.3, 2.6, 1.8), 39.0, true),
        "truck"
    );
    assert_eq!(
        namer.name_at(6, &side, place(116.0, -0.3, 2.6, 1.8), 40.2, true),
        UNKNOWN
    );
    // Not elsewhere, not a moving thing, not a person's size.
    let mut namer = Namer::default();
    boxes_at(&mut namer, vec![truck(area)]);
    namer.name_at(3, &back, place(115.0, 0.0, 0.4, 1.1), 10.1, true);
    boxes_at(&mut namer, vec![]);
    assert_eq!(
        namer.name_at(7, &side, place(120.0, 0.0, 2.6, 1.8), 12.0, true),
        UNKNOWN
    );
    assert_eq!(
        namer.name_at(8, &side, place(116.0, 0.0, 2.6, 1.8), 12.0, false),
        UNKNOWN
    );
    let person = standing(7.0, -1.0, 0.5, 0.5, 1.8);
    assert_eq!(
        namer.name_at(9, &person, place(115.5, 0.8, 0.5, 0.5), 12.0, true),
        UNKNOWN
    );
    // No place given (`name`): never taken over.
    assert_eq!(namer.name(10, &side, 12.0, true), UNKNOWN);
}

#[test]
fn a_thing_that_drove_and_stopped_remembers_it_moved() {
    // TODO 0.8 5e: a car drives 2 m/s for 4 s, then stands 6 s; a box stands all along.
    let mut tracker = Tracker::default();
    for k in 0..100 {
        let t = f64::from(k) * 0.1;
        let x = 10.0 + 2.0 * t.min(4.0);
        tracker.step(t, &[seen(x, 0.0), seen(10.0, 6.0)], HERE);
    }
    let listed = tracker.at(9.9);
    let car = listed.iter().find(|t| t.x[1].abs() < 1.0).expect("the car");
    let pole = listed.iter().find(|t| t.x[1] > 5.0).expect("the box");
    assert!(car.memory.moved, "{:?}", car.memory);
    let at = car.memory.moved_at.expect("where it moved");
    assert!(close(at[0], 18.0, 1.0), "{at:?}");
    assert!(
        car.memory.still_for(9.9) > 4.0,
        "{}",
        car.memory.still_for(9.9)
    );
    assert!(!pole.memory.moved);
    assert!(close(pole.memory.still_for(9.9), 9.9, 1e-9));
}

#[test]
fn a_new_thing_where_a_stopped_car_was_lost_takes_its_memory() {
    let mut tracker = Tracker::default();
    for k in 0..60 {
        let t = f64::from(k) * 0.1;
        tracker.step(t, &[seen(10.0 + 2.0 * t.min(4.0), 0.0)], HERE);
    }
    // Hidden 4 s (dropped after 3), then seen again as a new thing 0.5 m on.
    for k in 60..100 {
        tracker.step(f64::from(k) * 0.1, &[], HERE);
    }
    assert!(tracker.tracks.is_empty());
    assert_eq!(tracker.lost.len(), 1);
    for k in 100..104 {
        tracker.step(f64::from(k) * 0.1, &[seen(18.5, 0.0)], HERE);
    }
    let again = &tracker.at(10.3)[0];
    assert!(again.memory.moved, "{:?}", again.memory);
    // Far from it: a new thing with a memory of its own.
    let mut tracker = Tracker::default();
    for k in 0..100 {
        let t = f64::from(k) * 0.1;
        let groups = if k < 60 {
            vec![seen(10.0 + 2.0 * t.min(4.0), 0.0)]
        } else {
            vec![]
        };
        tracker.step(t, &groups, HERE);
    }
    for k in 100..104 {
        tracker.step(f64::from(k) * 0.1, &[seen(30.0, 0.0)], HERE);
    }
    assert!(!tracker.at(10.3)[0].memory.moved);
}
