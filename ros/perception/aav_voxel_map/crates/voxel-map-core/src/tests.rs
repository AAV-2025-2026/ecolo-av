use std::collections::BTreeSet;

use crate::*;

/// A small fixed random source (no crates): xorshift.
struct Rng(u64);

impl Rng {
    fn unit(&mut self) -> f64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        #[expect(clippy::cast_precision_loss, reason = "a test's random fraction")]
        let v = (self.0 >> 11) as f64 / (1u64 << 53) as f64;
        v
    }
    fn between(&mut self, lo: f64, hi: f64) -> f64 {
        lo + (hi - lo) * self.unit()
    }
}

fn close(a: f64, b: f64, tol: f64) -> bool {
    (a - b).abs() <= tol * (1.0 + a.abs().max(b.abs()))
}

fn cloud(rng: &mut Rng, n: usize, centre: Vec3, spread: f64) -> Vec<Vec3> {
    (0..n)
        .map(|_| {
            [
                centre[0] + rng.between(-spread, spread),
                centre[1] + rng.between(-spread, spread),
                centre[2] + rng.between(0.0, 2.5),
            ]
        })
        .collect()
}

/// Mean and sample covariance straight from the points, two passes.
fn direct(points: &[Vec3]) -> (Vec3, [f64; 6]) {
    #[expect(clippy::cast_precision_loss, reason = "a test's point count")]
    let n = points.len() as f64;
    let mut m = [0.0; 3];
    for p in points {
        for k in 0..3 {
            m[k] += p[k] / n;
        }
    }
    let mut c = [0.0; 6];
    for p in points {
        let d = [p[0] - m[0], p[1] - m[1], p[2] - m[2]];
        let o = [
            d[0] * d[0],
            d[0] * d[1],
            d[0] * d[2],
            d[1] * d[1],
            d[1] * d[2],
            d[2] * d[2],
        ];
        for k in 0..6 {
            c[k] += o[k] / (n - 1.0);
        }
    }
    (m, c)
}

#[test]
fn levels_halve_and_a_coarsest_block_is_a_64_m_chunk() {
    assert_eq!(Level::FINEST.voxel(), 0.125);
    assert_eq!(Level::FINEST.block(), 1.0);
    assert_eq!(Level::COARSEST.voxel(), 8.0);
    assert_eq!(Level::COARSEST.block(), 64.0);
    assert!(Level::COARSEST.parent().is_none());
    assert!(Level::new(LEVELS).is_none());
    // NDT's 1, 2 and 4 m cubes are levels 3, 4 and 5.
    let sizes: Vec<f64> = (3..6).filter_map(Level::new).map(Level::voxel).collect();
    assert_eq!(sizes, [1.0, 2.0, 4.0]);
}

#[test]
fn a_level_6_block_sits_on_its_ravtiles_chunk() {
    let grid = Grid::default();
    // map-chunks' own test: (-836, -900) is chunk (1, 0) on origin (-900, -900).
    let key = grid
        .voxel_at([-836.0, -900.0, 1.0], Level::COARSEST)
        .unwrap();
    let (block, _) = key.split();
    assert_eq!((block.at[0], block.at[1]), (1, 0));
    let key = grid
        .voxel_at([-900.1, -836.1, 1.0], Level::COARSEST)
        .unwrap();
    assert_eq!(&key.split().0.at[..2], &[-1, 0]);
}

#[test]
fn split_and_join_go_round_negative_keys_too() {
    let grid = Grid::default();
    let mut rng = Rng(7);
    for _ in 0..500 {
        let p = [
            rng.between(-1000.0, 1000.0),
            rng.between(-1000.0, 1000.0),
            rng.between(-50.0, 50.0),
        ];
        for level in Level::all() {
            let key = grid.voxel_at(p, level).unwrap();
            let (block, index) = key.split();
            assert!(index < 512);
            assert_eq!(VoxelKey::join(block, index), key);
            // The point lies inside its voxel.
            let c = grid.centre(key);
            for k in 0..3 {
                assert!((p[k] - c[k]).abs() <= level.voxel() / 2.0 + 1e-9);
            }
        }
    }
    assert!(grid.voxel_at([f64::NAN, 0.0, 0.0], Level::FINEST).is_none());
    assert!(grid.voxel_at([1e300, 0.0, 0.0], Level::FINEST).is_none());
}

#[test]
fn shifting_the_sums_to_another_centre_is_exact() {
    let mut rng = Rng(3);
    let points = cloud(&mut rng, 200, [1.0, 2.0, 0.0], 0.06);
    let (c, c2) = ([1.0, 2.0, 1.25], [0.9, 2.2, 1.0]);
    let (mut a, mut b) = (Stats::default(), Stats::default());
    for p in &points {
        a.add_point(*p, c);
        b.add_point(*p, c2);
    }
    let moved = a.shifted([c[0] - c2[0], c[1] - c2[1], c[2] - c2[2]]);
    for k in 0..3 {
        assert!(close(moved.s[k], b.s[k], 1e-12));
    }
    for k in 0..6 {
        assert!(close(moved.ss[k], b.ss[k], 1e-12));
    }
}

#[test]
fn mean_and_covariance_are_ndt_cores_from_any_level() {
    // Points in one 1 m cube (level 3), filled through level 0 near the car: level 3's sums,
    // carried up from level 2's, give the points' own mean and (n − 1) covariance.
    let mut rng = Rng(11);
    let points = cloud(&mut rng, 400, [-500.5, 300.5, 0.0], 0.45);
    let points: Vec<Vec3> = points
        .into_iter()
        .map(|p| [p[0], p[1], p[2] * 0.36 + 0.05])
        .collect();
    let mut map = VoxelMap::new(Grid::default(), Rings::default());
    let car = [-503.0, 300.0, 0.0];
    assert_eq!(map.insert_cloud(&points, car, 100), points.len());
    let key = map
        .grid
        .voxel_at(points[0], Level::new(3).unwrap())
        .unwrap();
    let stats = map.stats(key).unwrap();
    assert_eq!(stats.n, 400);
    let (m, c) = direct(&points);
    let mean = stats.mean(map.grid.centre(key)).unwrap();
    let cov = stats.covariance().unwrap();
    for k in 0..3 {
        assert!(close(mean[k], m[k], 1e-12), "{mean:?} {m:?}");
    }
    for k in 0..6 {
        assert!(close(cov[k], c[k], 1e-9), "{cov:?} {c:?}");
    }
}

#[test]
fn every_parent_is_the_sum_of_its_children_while_the_car_crosses_the_rings() {
    // The design review's finding 1: a car driving past ring edges, fine blocks dropped
    // behind it. Every level from 3 up still holds exactly the points that went in.
    let mut rng = Rng(5);
    let mut map = VoxelMap::new(Grid::default(), Rings::default());
    let mut all = Vec::new();
    for step in 0..40u32 {
        let car = [f64::from(step) * 3.0, 0.0, 0.0];
        let points = cloud(&mut rng, 300, [car[0] + 10.0, 5.0, 0.0], 30.0);
        map.insert_cloud(&points, car, u64::from(step) * 100);
        all.extend(points.into_iter().filter(|p| {
            ((p[0] - car[0]).powi(2) + (p[1] - car[1]).powi(2) + (p[2] - car[2]).powi(2)).sqrt()
                <= 64.0
        }));
        map.forget(car, 0);
    }
    for level in (3..LEVELS).filter_map(Level::new) {
        let total: u64 = map.voxels(level).iter().map(|(_, s)| u64::from(s.n)).sum();
        assert_eq!(total, all.len() as u64, "{level}");
    }
    // And each level-4 voxel's sums equal its level-3 children's, moved.
    let fine = Level::new(3).unwrap();
    for (key, stats) in map.voxels(Level::new(4).unwrap()) {
        let centre = map.grid.centre(key);
        let mut sum = Stats::default();
        for (child, s) in map
            .voxels(fine)
            .into_iter()
            .filter(|(k, _)| k.parent() == Some(key))
        {
            let c = map.grid.centre(child);
            sum.merge(&s.shifted([c[0] - centre[0], c[1] - centre[1], c[2] - centre[2]]));
        }
        assert_eq!(sum.n, stats.n);
        for k in 0..6 {
            assert!(close(sum.ss[k], stats.ss[k], 1e-9));
        }
    }
}

#[test]
fn a_point_goes_into_its_rings_level_and_up_never_finer() {
    let rings = Rings::default();
    assert_eq!(rings.finest(5.0), Level::new(0));
    assert_eq!(rings.finest(20.0), Level::new(1));
    assert_eq!(rings.finest(50.0), Level::new(2));
    assert_eq!(rings.finest(70.0), None);
    let mut map = VoxelMap::new(Grid::default(), rings);
    map.insert_cloud(&[[20.0, 0.0, 1.0], [70.0, 0.0, 1.0]], [0.0; 3], 0);
    assert!(map.voxels(Level::FINEST).is_empty());
    assert_eq!(map.voxels(Level::new(1).unwrap()).len(), 1);
    assert_eq!(map.voxels(Level::COARSEST).len(), 1);
}

#[test]
fn hits_count_clouds_misses_clear_and_unknown_air_gets_no_record() {
    let mut map = VoxelMap::new(Grid::default(), Rings::default());
    let p = [3.0, 0.0, 0.5];
    // Ten points in one voxel, one cloud: one hit.
    map.insert_cloud(&[p; 10], [0.0; 3], 0);
    let key = map.grid.voxel_at(p, Level::FINEST).unwrap();
    assert_eq!(map.stats(key).unwrap().hits, 1);
    assert!(map.stats(key).unwrap().occupied());
    // Rays through it: occupied no longer (0.85 − 3 × 0.41 < 0).
    for _ in 0..3 {
        map.miss(p, Level::FINEST);
    }
    assert!(!map.stats(key).unwrap().occupied());
    // Its parents saw the misses too.
    let up = map.grid.voxel_at(p, Level::COARSEST).unwrap();
    assert_eq!(map.stats(up).unwrap().misses, 3);
    // A ray through air makes nothing.
    let blocks = map.block_count();
    map.miss([40.0, 40.0, 0.5], Level::FINEST);
    assert_eq!(map.block_count(), blocks);
}

#[test]
fn halving_keeps_the_mean_and_covariance() {
    let mut rng = Rng(9);
    let points = cloud(&mut rng, 64, [2.0, 2.0, 0.0], 0.1);
    let mut map = VoxelMap::new(Grid::default(), Rings::default());
    map.insert_cloud(&points, [0.0; 3], 0);
    let key = map
        .grid
        .voxel_at(points[0], Level::new(4).unwrap())
        .unwrap();
    let before = *map.stats(key).unwrap();
    map.halve();
    let after = *map.stats(key).unwrap();
    assert_eq!(after.n, before.n / 2);
    let c = map.grid.centre(key);
    let (m0, m1) = (before.mean(c).unwrap(), after.mean(c).unwrap());
    for k in 0..3 {
        assert!(close(m0[k], m1[k], 1e-12));
    }
}

#[test]
fn forgetting_drops_only_the_fine_blocks_behind_the_car() {
    let mut map = VoxelMap::new(Grid::default(), Rings::default());
    map.insert_cloud(&[[3.0, 0.0, 0.5]], [0.0; 3], 0);
    let coarse = map.voxels(Level::COARSEST).len();
    // The car 100 m on: the ring levels' blocks are behind every ring.
    let dropped = map.forget([100.0, 0.0, 0.0], 0);
    assert_eq!(dropped, 3);
    assert!(map.voxels(Level::FINEST).is_empty());
    assert_eq!(map.voxels(Level::COARSEST).len(), coarse);
    // Near, but not hit since 50 ms: gone too.
    map.insert_cloud(&[[3.0, 0.0, 0.5]], [0.0; 3], 10);
    map.forget([0.0; 3], 50);
    assert!(map.voxels(Level::FINEST).is_empty());
}

#[test]
fn a_ray_through_a_voxel_seen_before_wears_it_away() {
    let mut map = VoxelMap::default();
    let level = Level::new(1).expect("level 1");
    // A post 5 m ahead, seen once at t = 0.
    let post = [5.1, 0.1, 1.0];
    map.insert_cloud(&[post], [0.0; 3], 0);
    let key = map.grid.voxel_at(post, level).expect("a key");
    assert!(map.stats(key).expect("the post").occupied());
    // Then a wall 10 m ahead, seen through where the post was: three clouds.
    let wall = [10.1, 0.1, 1.0];
    for t in 1..=3 {
        map.insert_cloud(&[wall], [0.0; 3], t);
        assert_eq!(map.cast([0.0, 0.1, 1.0], &[wall], level, 15.0, t), 1);
    }
    let post_stats = map.stats(key).expect("still held");
    assert_eq!(post_stats.misses, 3);
    assert!(!post_stats.occupied(), "seen through: no longer occupied");
    // The wall's own voxel is the ray's end: never missed.
    let wall_key = map.grid.voxel_at(wall, level).expect("a key");
    assert_eq!(map.stats(wall_key).expect("the wall").misses, 0);
}

#[test]
fn a_ray_past_its_reach_is_not_cast() {
    let mut map = VoxelMap::default();
    let level = Level::new(1).expect("level 1");
    assert_eq!(map.cast([0.0; 3], &[[20.0, 0.0, 1.0]], level, 15.0, 0), 0);
}

#[test]
fn the_band_keeps_what_stands_between_kerb_and_roof() {
    let mut map = VoxelMap::default();
    let level = Level::new(1).expect("level 1");
    // The car at (100, 50) in odom, facing +y: base_link x is odom y.
    let car = [100.0, 50.0, 0.0];
    let points = [
        [100.1, 55.1, 0.05], // the road: under the band
        [100.1, 56.1, 1.0],  // a person: in it
        [100.1, 57.1, 4.0],  // a branch: over it
        [100.1, 90.1, 1.0],  // past the range
    ];
    map.insert_cloud(&points, car, 0);
    let to_base = |p: Vec3| [p[1] - car[1], car[0] - p[0], p[2]];
    let band = Band {
        min_height: 0.3,
        max_height: 1.9,
        range: 30.0,
    };
    let kept: Vec<Vec3> = map.band(level, to_base, |_, _| 0.0, band).collect();
    assert_eq!(kept.len(), 1);
    assert!(close(kept[0][0], 6.1, 1e-9) && close(kept[0][1], -0.1, 1e-9));
}

#[test]
fn the_live_map_remembers_a_post_and_lets_go_of_one_that_left() {
    let mut live = LiveMap::new(LiveRules::default());
    let band = Band {
        min_height: 0.3,
        max_height: 1.9,
        range: 30.0,
    };
    let lidar = [0.9, 0.1, 1.1]; // level with the person, so the rays pass through them
    let post = [5.1, 0.1, 1.0];
    let wall = [10.1, 0.1, 1.0];
    // A person 5 m ahead for a second, then gone: the wall behind is seen through them.
    for tick in 0..10 {
        live.add(&[post, wall], [0.0; 3], lidar, f64::from(tick) * 0.1);
    }
    assert_eq!(live.cubes(|p| p, |_, _| 0.0, band).count(), 2);
    for tick in 10..20 {
        live.add(&[wall], [0.0; 3], lidar, f64::from(tick) * 0.1);
    }
    let left: Vec<Vec3> = live.cubes(|p| p, |_, _| 0.0, band).collect();
    assert_eq!(left.len(), 1, "the person left: {left:?}");
    assert!(close(left[0][0], 10.1, 0.13));
}

#[test]
fn a_baked_chunk_reads_back_the_same() {
    // A wall and some road across three chunks, baked at level 1 and carried up.
    let points: Vec<Vec3> = (0..400)
        .map(|i| {
            let k = f64::from(i);
            [
                -840.0 + k * 0.2,
                -830.0 + (k * 0.37) % 3.0,
                (k * 0.13) % 2.0,
            ]
        })
        .collect();
    let level = Level::new(1).expect("a level");
    let mut map = VoxelMap::new(Grid::default(), Rings::only(level));
    assert_eq!(map.insert_cloud(&points, [0.0; 3], 0), points.len());
    assert!(
        map.voxels(Level::FINEST).is_empty(),
        "nothing finer than asked"
    );
    let chunks: BTreeSet<_> = Level::all()
        .flat_map(|l| map.voxels(l))
        .map(|(k, _)| file::chunk_of(k))
        .collect();
    assert_eq!(chunks, BTreeSet::from([(0, 1), (1, 1), (2, 1)]));
    let mut back = VoxelMap::new(Grid::default(), Rings::only(level));
    for chunk in &chunks {
        let mut bytes = Vec::new();
        let voxels = map.chunk(*chunk);
        file::write(&mut bytes, voxels.iter().map(|(k, s)| (*k, s))).expect("written");
        let read = file::read(&mut bytes.as_slice()).expect("read");
        assert_eq!(read.len(), voxels.len());
        back.load(read);
    }
    for l in Level::all() {
        let (a, b) = (map.voxels(l), back.voxels(l));
        assert_eq!(a.len(), b.len(), "{l}");
        for ((ka, sa), (kb, sb)) in a.iter().zip(&b) {
            assert_eq!((ka, sa.n, sa.hits), (kb, sb.n, sb.hits));
            // Kept as f32: the same to a part in ten million.
            for (a, b) in sa.s.iter().chain(&sa.ss).zip(sb.s.iter().chain(&sb.ss)) {
                assert!((a - b).abs() <= 1e-6 * a.abs().max(1.0), "{a} {b}");
            }
        }
    }
    assert!(matches!(
        file::read(&mut &b"not a voxel file"[..]),
        Err(file::FileError::NotVoxels)
    ));
}

#[test]
fn the_screens_see_fine_cubes_near_and_coarse_ones_far() {
    // A post every 6 m out to 60 m, hit by three clouds.
    let mut live = LiveMap::new(LiveRules::default());
    let posts: Vec<Vec3> = (1..=10)
        .flat_map(|k| (0..10).map(move |i| [f64::from(k) * 6.0, 0.1, 0.3 + f64::from(i) * 0.1]))
        .collect();
    for t in 0..3 {
        live.add(&posts, [0.0; 3], [0.0, 0.0, 1.8], f64::from(t) * 0.1);
    }
    let rings = screen_rings();
    let shown: Vec<(Vec3, Level)> = live
        .map
        .lod([0.0; 3], &rings)
        .map(|v| (v.centre, v.level))
        .collect();
    for (c, level) in &shown {
        let d = c[0].hypot(c[1]);
        let ring = rings
            .iter()
            .find(|r| r.level == *level)
            .expect("a ring's level");
        assert!(d < ring.reach, "{level} at {d:.1} m");
    }
    let at = |n: u8| shown.iter().filter(|(_, l)| l.number() == n).count();
    assert!(
        at(1) > 0 && at(2) > 0 && at(3) > 0,
        "{:?}",
        (at(1), at(2), at(3), at(4))
    );
    // A post 6 m away: 0.25 m cubes; 42 m away: 2 m ones only.
    assert!(shown
        .iter()
        .any(|(c, l)| l.number() == 1 && (c[0] - 6.0).abs() < 0.5));
    assert!(shown.iter().all(|(c, l)| c[0] < 32.0 || l.number() == 4));
}

#[test]
fn the_screens_know_the_road_from_what_stands_on_it() {
    // A flat road 2 to 6 m ahead (points 0 to 4 cm up) and a post at 4 m, 0.3 to 1.2 m up.
    let mut live = LiveMap::new(LiveRules::default());
    let road: Vec<Vec3> = (0..40)
        .flat_map(|i| {
            (0..8).map(move |j| {
                let x = 2.0 + f64::from(i) * 0.1;
                [x, -0.4 + f64::from(j) * 0.1, 0.01 * f64::from((i + j) % 5)]
            })
        })
        .collect();
    let post: Vec<Vec3> = (0..10)
        .map(|k| [4.0, 2.1, 0.3 + f64::from(k) * 0.1])
        .collect();
    let cloud: Vec<Vec3> = road.iter().chain(&post).copied().collect();
    for t in 0..3 {
        live.add(&cloud, [0.0; 3], [0.0, 0.0, 1.8], f64::from(t) * 0.1);
    }
    let fine: Vec<LodVoxel> = live
        .map
        .lod([0.0; 3], &screen_rings())
        .filter(|v| v.level.number() == 1)
        .collect();
    let (ground, standing): (Vec<&LodVoxel>, Vec<&LodVoxel>) = fine.iter().partition(|v| v.ground);
    assert!(!ground.is_empty(), "the road's voxels are ground");
    assert!(
        ground.iter().all(|v| (v.centre[1]).abs() < 1.0),
        "{ground:?}"
    );
    assert!(
        standing.iter().any(|v| (v.centre[1] - 2.1).abs() < 0.3),
        "the post stands: {standing:?}"
    );
    assert!(standing.iter().all(|v| v.centre[2] > 0.0), "{standing:?}");
}

#[test]
fn a_voxel_lies_flat_by_its_points_mean_and_spread() {
    let c = [0.0, 0.0, 0.125];
    let mut low = Stats::default();
    for z in [0.0, 0.02, 0.04] {
        low.add_point([0.0, 0.0, z], c);
    }
    assert!(lies_flat(&low, c));
    let mut tall = low;
    tall.add_point([0.0, 0.0, 0.24], c);
    assert!(
        !lies_flat(&tall, c),
        "a point at 0.24 m lifts it off the road"
    );
    assert!(!lies_flat(&Stats::default(), c), "no points: not the road");
}
