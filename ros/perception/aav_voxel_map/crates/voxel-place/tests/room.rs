//! The Lab's room baked two ways, on the same made-up passes: scene-core's 0.2 m cells in
//! (x, y) (today's) and the voxel map's 0.25 m voxels (the `voxels/` layer). Both must drop
//! the room; the voxels must keep the people the cells hide (beside a wall, under a table).
//!
//! `cargo test -p voxel-place --test room -- --nocapture` prints the scores.

use std::collections::BTreeSet;

use voxel_map_core::{bake_room, Grid, Level, RoomPass, Still};

const CUBE: f64 = 0.25;

/// A cube's centre, as the voxels node gives them: 0.25 m cubes from 0.
fn cube(i: i32, j: i32, k: i32) -> [f64; 3] {
    [i, j, k].map(|n| (f64::from(n) + 0.5) * CUBE)
}

/// The room's cubes: four walls (8 x 8 m), a table (top at 0.75 m on 4 legs) and a shelf.
fn room() -> BTreeSet<(i32, i32, i32)> {
    let mut out = BTreeSet::new();
    for n in -16..16 {
        for k in 0..9 {
            out.extend([(n, -16, k), (n, 15, k), (-16, n, k), (15, n, k)]);
        }
    }
    // The table: x 1.0..2.25, y -2.0..-1.0, its top in cube 3 (0.75-1.0 m).
    for i in 4..9 {
        for j in -8..-4 {
            out.insert((i, j, 3));
        }
    }
    for (i, j) in [(4, -8), (8, -8), (4, -5), (8, -5)] {
        out.extend((0..3).map(|k| (i, j, k)));
    }
    // A shelf on the far wall, 0.5 m deep.
    for j in 4..10 {
        for k in 0..8 {
            out.extend([(13, j, k), (14, j, k)]);
        }
    }
    out
}

/// A person standing at cube (i, j), `tall` cubes high.
fn person(i: i32, j: i32, tall: i32) -> Vec<(i32, i32, i32)> {
    (0..tall).flat_map(|k| [(i, j, k), (i + 1, j, k)]).collect()
}

/// A cloud: the room (a cube now and then in its neighbour, the lidar's wobble) and people.
fn cloud(n: u32, people: &[(i32, i32, i32)]) -> Vec<[f64; 3]> {
    room()
        .iter()
        .chain(people)
        .enumerate()
        .map(|(m, &(i, j, k))| {
            // About one cube in ten moves a cube along x or y, which by the cloud.
            let wobble = (m as u32).wrapping_mul(2_654_435_761).wrapping_add(n * 97) % 20;
            match wobble {
                0 => cube(i + 1, j, k),
                1 => cube(i, j + 1, k),
                _ => cube(i, j, k),
            }
        })
        .collect()
}

#[test]
fn the_voxels_keep_the_people_the_cells_hide() {
    let level = Level::new(1).expect("level 1");
    // Three still passes, someone in a different place in each (the one recording).
    let walkers = [person(-4, 4, 7), person(-2, 8, 7), person(0, -12, 7)];
    let mut cells = Vec::new();
    let mut voxels = Vec::new();
    for walker in &walkers {
        let mut r = scene_core::Recorder::new(scene_core::RESOLUTION).expect("cells");
        let mut v = RoomPass::new(Grid::default(), level);
        for n in 0..30 {
            let c = cloud(n, walker);
            r.add(&c);
            v.add(&c);
        }
        cells.push(r.finish().expect("pass"));
        voxels.push(v);
    }
    let scene = scene_core::bake(&cells, "room", "base_link", "test")
        .expect("cells baked")
        .scene;
    let baked = bake_room(&voxels).expect("voxels baked");
    let still = Still::new(&baked.map, level);

    // Afterwards: the room, and three people: beside the west wall (0.25 m off it), under
    // the table (crouched, 0.5 m), in front of the shelf (0.25 m off it).
    let cases = [
        ("in the open", person(-2, -2, 7)),
        ("beside a wall", person(-14, 0, 7)),
        ("under the table", person(5, -7, 2)),
        ("at the shelf", person(11, 6, 7)),
    ];
    let mut room_cells = 0;
    let mut room_voxels = 0;
    let mut total = 0;
    println!(
        "{:<16} {:>7} {:>7} {:>7}",
        "person", "cubes", "cells", "voxels"
    );
    for (n, (name, p)) in cases.iter().enumerate() {
        let c = cloud(100 + n as u32, &[]);
        total += c.len();
        room_cells += c.len() - scene.new_only(c.clone(), 1).0.len();
        room_voxels += c.len() - still.new_only(c, 1).0.len();
        let pts: Vec<[f64; 3]> = p.iter().map(|&(i, j, k)| cube(i, j, k)).collect();
        let kept_cells = scene.new_only(pts.clone(), 1).0.len();
        let kept_voxels = still.new_only(pts.clone(), 1).0.len();
        println!(
            "{name:<16} {:>7} {kept_cells:>7} {kept_voxels:>7}",
            pts.len()
        );
        assert!(kept_voxels >= kept_cells, "{name}");
        if *name == "in the open" {
            assert_eq!((kept_cells, kept_voxels), (pts.len(), pts.len()));
        }
        if *name == "under the table" {
            assert!(kept_voxels > 0, "the voxels see the person under the table");
        }
    }
    println!(
        "room cubes dropped: cells {room_cells}/{total}, voxels {room_voxels}/{total}; \
         still: {} cells, {} voxels (+{} let go)",
        scene.cells.len(),
        baked.still,
        baked.gone
    );
    assert_eq!(room_voxels, total, "every room cube dropped");
    assert_eq!(room_cells, total);
}
