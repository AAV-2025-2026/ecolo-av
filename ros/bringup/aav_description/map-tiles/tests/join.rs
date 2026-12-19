//! The map joiner on a small made-up campus: chunks outside the footprint stay the same
//! files, the guess stays where the drives saw nothing, a second join replaces the
//! first, and the manifest keeps every layer and record (the design's step 1, "Done when");
//! a joined chunk's `voxels/` match its new `ndt/` (step 3).
//!
//! ```text
//!  y
//!  64 ┌────────┬────────┬────────┬────────┐   64 m chunks from (0, 0)
//!     │  0_0   │  1_0   │  2_0   │  3_0   │   the lot: x 100-120, y 20-40;
//!     │        │  ┌─────┼──┐     │        │   its footprint 12 m round: x 88-132
//!     │        │  │ lot │  │     │        │   (chunks 1_0 and 2_0 only)
//!     │        │  └─────┼──┘     │        │   the drives saw x 90-130, y 10-50, not
//!   0 └────────┴────────┴────────┴────────┘   the corner x 92-98, y 42-50 (a van)
//!     0       64      128      192      256 x
//! ```

use std::collections::BTreeMap;
use std::fs;
use std::path::{Path, PathBuf};

use map_chunks::files::{read_chunk, write_chunk};
use map_chunks::{ChunkKey, Detail, Grid, OccupancyChunk, Point};
use map_tiles::items::ObjectsFile;
use map_tiles::join::{join, next_folder, AreaMap, Footprint, Join, JoinError};
use map_tiles::{Layer, Manifest, ObjectClass, ObjectSource};

type P3 = ndt_core::Point;

fn scratch(name: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!("map-tiles-join-{name}-{}", std::process::id()));
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).expect("a scratch folder");
    dir
}

fn grid() -> Grid {
    Grid::new(Point::new(0.0, 0.0), 64.0).expect("a grid")
}

fn write_pcd(path: &Path, points: &[P3]) {
    fs::create_dir_all(path.parent().expect("a folder")).expect("its folder");
    let mut bytes = Vec::new();
    ndt_core::pcd::write(&mut bytes, points).expect("written");
    fs::write(path, bytes).expect("written");
}

fn read_pcd(path: &Path) -> Vec<P3> {
    ndt_core::pcd::read(fs::File::open(path).expect("there")).expect("a pcd")
}

/// Every NDT point of a folder.
fn all_ndt(dir: &Path) -> Vec<[f64; 3]> {
    let mut points = Vec::new();
    for entry in fs::read_dir(dir.join("ndt")).expect("ndt/") {
        let path = entry.expect("an entry").path();
        if path.extension().is_some_and(|x| x == "pcd") {
            points.extend(read_pcd(&path).iter().map(|p| [p.x, p.y, p.z]));
        }
    }
    points
}

/// The voxels/ layer of `points`, written into `dir` from scratch, 1 m and up as the
/// campus's (`voxel-bake ... 3`): how many files.
fn bake_voxels(points: &[[f64; 3]], dir: &Path) -> usize {
    let map = voxel_place::bake(points, voxel_place::BAKE_LEVEL);
    let keep = voxel_place::level_for(1.0).expect("a level");
    voxel_place::write_layer(&map, dir, keep)
        .expect("written")
        .chunks
}

/// The guess: a point every 2 m at z = 1 in chunks 0_0 to 3_0, free costmap everywhere,
/// two objects from OpenStreetMap, and the layers Python writes (`voxels/` baked from it).
fn guess(dir: &Path) {
    let grid = grid();
    for i in 0..4 {
        let key = ChunkKey::new(i, 0);
        let c = grid.corner(key);
        let points: Vec<P3> = (0..32)
            .flat_map(|a| (0..32).map(move |b| (a, b)))
            .map(|(a, b)| {
                P3::new(
                    c.x + 1.0 + 2.0 * f64::from(a),
                    c.y + 1.0 + 2.0 * f64::from(b),
                    1.0,
                )
            })
            .collect();
        write_pcd(&Layer::Ndt.path(dir, key), &points);
        for detail in [Detail::Fine, Detail::Coarse] {
            let side = grid.cells_per_side(detail);
            let chunk = OccupancyChunk::from_cells(&grid, key, detail, vec![0; side * side])
                .expect("a chunk");
            fs::create_dir_all(map_chunks::files::detail_dir(dir, detail)).expect("a folder");
            write_chunk(dir, &chunk).expect("written");
        }
        fs::create_dir_all(dir.join("cells")).expect("a folder");
        fs::write(dir.join("cells").join(format!("{key}.bin")), b"AAVC cells").expect("w");
    }
    fs::create_dir_all(dir.join("objects")).expect("a folder");
    fs::write(
        dir.join("objects/0_0.yaml"),
        "version: 1\nobjects:\n- {id: 3, class: tree, ring: [[10, 10], [11, 10], [11, 11]], source: map}\n",
    )
    .expect("w");
    fs::write(
        dir.join("objects/1_0.yaml"),
        "version: 1\nobjects:\n- {id: 5, class: building, ring: [[104, 24], [108, 24], [108, 28], [104, 28]], source: map}\n",
    )
    .expect("w");
    for (path, bytes) in [
        ("lamps/1_0.yaml", "version: 1\nlamps: []\n"),
        ("ndt/1_0.pcd.gz", "old gzip"),
        ("ndt/1_0.pcd.br", "old brotli"),
        ("ndt/0_0.pcd.gz", "gzip"),
    ] {
        let path = dir.join(path);
        fs::create_dir_all(path.parent().expect("a folder")).expect("a folder");
        fs::write(path, bytes).expect("w");
    }
    let voxels = bake_voxels(&all_ndt(dir), &dir.join("voxels"));
    fs::write(
        dir.join("chunks.yaml"),
        format!(
            "version: 3\norigin: [0.0, 0.0]\nsize: 64.0\nfine: 4\ncoarse: 4\n\
             layers: {{fine: 4, coarse: 4, ndt: 4, objects: 2, cells: 4, lamps: 1, voxels: {voxels}}}\n\
             datum: [45.386, -75.696]\nmade_by: {{tool: campus_world, osm: carleton.osm}}\n"
        ),
    )
    .expect("w");
}

/// Is `p` in the corner the drives never saw?
fn hidden(x: f64, y: f64) -> bool {
    (92.0..98.0).contains(&x) && (42.0..50.0).contains(&y)
}

/// An area map: points every 1.5 m at height `z` where the drives saw (and some past the
/// footprint, at x 140), a 2D map with a wall along y = 30, and three labels.
fn area(dir: &Path, z: f64, label_x: f64) {
    let mut points = Vec::new();
    for a in 0..27 {
        for b in 0..27 {
            let (x, y) = (90.5 + 1.5 * f64::from(a), 10.5 + 1.5 * f64::from(b));
            if !hidden(x, y) {
                points.push(P3::new(x, y, z));
            }
        }
    }
    points.extend((0..10).map(|k| P3::new(140.0, 10.0 + 3.0 * f64::from(k), z)));
    write_pcd(&dir.join("ndt.pcd"), &points);
    // 2D map: 0.5 m cells from (80, 0), 120 x 120.
    let (w, h) = (120usize, 120usize);
    let mut rows = vec![128u8; w * h]; // bottom row first, as ROS
    for row in 0..h {
        for col in 0..w {
            let (x, y) = (80.25 + 0.5 * col as f64, 0.25 + 0.5 * row as f64);
            if (90.0..130.0).contains(&x) && (10.0..50.0).contains(&y) && !hidden(x, y) {
                rows[row * w + col] = if (29.5..30.5).contains(&y) && (100.0..120.0).contains(&x) {
                    0
                } else {
                    254
                };
            }
        }
    }
    let mut pgm = format!("P5\n{w} {h}\n255\n").into_bytes();
    for row in (0..h).rev() {
        pgm.extend_from_slice(&rows[row * w..(row + 1) * w]);
    }
    fs::write(dir.join("map2d.pgm"), pgm).expect("w");
    fs::write(
        dir.join("map2d.yaml"),
        "image: map2d.pgm\nmode: trinary\nresolution: 0.5\norigin: [80.0, 0.0, 0.0]\nnegate: 0\n\
         occupied_thresh: 0.65\nfree_thresh: 0.25\nplaced: {method: gps}\n",
    )
    .expect("w");
    fs::write(
        dir.join("labels.yaml"),
        format!(
            "version: 1\nframe: map\nlabels:\n\
             - {{id: 1, class: parked_car, region: {{centre_m: [{label_x}, 35.0], size_m: [2.0, 4.5]}}, source: person}}\n\
             - {{id: 2, class: other, region: {{centre_m: [115.0, 35.0], size_m: [1.0, 1.0]}}, source: passes, seen_in: [a]}}\n\
             - {{id: 3, class: pole, region: {{centre_m: [200.0, 35.0], size_m: [0.3, 0.3]}}, source: person}}\n"
        ),
    )
    .expect("w");
    fs::write(
        dir.join("ndt.yaml"),
        "frame: map\narea: lot:P4\ndrives: [bags/2026-12-20_campus_1, bags/2026-12-20_campus_2]\n",
    )
    .expect("w");
}

fn lot() -> (String, Footprint) {
    Footprint::read_area("area: lot:P4\nring: [[100, 20], [120, 20], [120, 40], [100, 40]]\n")
        .expect("a footprint")
}

/// Every file under `dir` (relative path, bytes).
fn snapshot(dir: &Path) -> BTreeMap<PathBuf, Vec<u8>> {
    fn walk(root: &Path, dir: &Path, out: &mut BTreeMap<PathBuf, Vec<u8>>) {
        for entry in fs::read_dir(dir).expect("a folder") {
            let path = entry.expect("an entry").path();
            if path.is_dir() {
                walk(root, &path, out);
            } else {
                let rel = path.strip_prefix(root).expect("inside").to_path_buf();
                out.insert(rel, fs::read(&path).expect("reads"));
            }
        }
    }
    let mut out = BTreeMap::new();
    walk(dir, dir, &mut out);
    out
}

struct Made {
    root: PathBuf,
    source: PathBuf,
    first: PathBuf,
}

/// The guess in `chunks/`, one area map joined into `chunks-1/`.
fn made(name: &str) -> (Made, map_tiles::join::Report) {
    let root = scratch(name);
    let source = root.join("chunks");
    guess(&source);
    let drive = root.join("lot");
    fs::create_dir_all(&drive).expect("a folder");
    area(&drive, 2.0, 110.0);
    let (id, footprint) = lot();
    let map = AreaMap::read(&drive).expect("the area map reads");
    let first = next_folder(&source).expect("a name");
    assert_eq!(first.file_name().and_then(|n| n.to_str()), Some("chunks-1"));
    let report = join(&Join {
        source: &source,
        out: &first,
        area: &id,
        footprint: &footprint,
        map: &map,
        baked: "2026-12-21T15:02Z".into(),
    })
    .expect("joins");
    (
        Made {
            root,
            source,
            first,
        },
        report,
    )
}

#[test]
fn chunks_outside_the_footprint_are_the_same_files_and_the_source_is_untouched() {
    let root = scratch("untouched");
    let source = root.join("chunks");
    guess(&source);
    let before = snapshot(&source);
    let drive = root.join("lot");
    fs::create_dir_all(&drive).expect("a folder");
    area(&drive, 2.0, 110.0);
    let (id, footprint) = lot();
    let map = AreaMap::read(&drive).expect("reads");
    let out = root.join("chunks-1");
    join(&Join {
        source: &source,
        out: &out,
        area: &id,
        footprint: &footprint,
        map: &map,
        baked: "2026-12-21T15:02Z".into(),
    })
    .expect("joins");
    assert_eq!(
        snapshot(&source),
        before,
        "the folder joined from never changes"
    );
    // Chunks 0_0 and 3_0 are outside the footprint: every file of theirs is the same file.
    let after = snapshot(&out);
    for (rel, bytes) in &before {
        let name = rel.file_name().and_then(|n| n.to_str()).unwrap_or_default();
        if name.starts_with("0_0") || name.starts_with("3_0") {
            assert_eq!(after.get(rel), Some(bytes), "{} differs", rel.display());
            #[cfg(unix)]
            {
                use std::os::unix::fs::MetadataExt;
                let ino = |p: &Path| fs::metadata(p).expect("there").ino();
                assert_eq!(
                    ino(&source.join(rel)),
                    ino(&out.join(rel)),
                    "{}: a hard link",
                    rel.display()
                );
            }
        }
    }
    assert!(!root.join(".chunks-1.part").exists());
    let _ = fs::remove_dir_all(root);
}

#[test]
fn inside_the_footprint_the_drives_replace_the_guess_where_they_saw() {
    let (m, report) = made("inside");
    let mut points = read_pcd(&Layer::Ndt.path(&m.first, ChunkKey::new(1, 0)));
    points.extend(read_pcd(&Layer::Ndt.path(&m.first, ChunkKey::new(2, 0))));
    let (_, footprint) = lot();
    let flat = |p: &P3| Point::new(p.x, p.y);
    let guess_in: Vec<&P3> = points
        .iter()
        .filter(|p| p.z == 1.0 && footprint.contains(flat(p)))
        .collect();
    assert!(!guess_in.is_empty(), "some guess is left inside");
    // The guess is left only where the drives saw nothing: the hidden corner, or the edge
    // of the footprint beyond what they saw (x below 90 or above 130, y below 10 or above 50).
    for p in &guess_in {
        let unseen = hidden(p.x, p.y) || p.x < 90.0 || p.x >= 131.0 || p.y < 10.0 || p.y >= 51.0;
        assert!(
            unseen,
            "a guessed point the drives saw is still there: {p:?}"
        );
    }
    assert!(
        guess_in.iter().any(|p| hidden(p.x, p.y)),
        "the hidden corner keeps the guess"
    );
    // Every drive point inside the footprint is in; none outside it (no fit: a hard cut).
    let drive: Vec<&P3> = points.iter().filter(|p| p.z == 2.0).collect();
    assert!(drive.iter().all(|p| footprint.contains(flat(p))));
    assert!(drive.len() > 600, "{}", drive.len());
    assert!(
        !drive.iter().any(|p| p.x > 135.0),
        "the points past the footprint stay out"
    );
    // Outside the footprint in a changed chunk, the guess is all there.
    assert!(points
        .iter()
        .any(|p| p.z == 1.0 && (p.x - 67.0).abs() < 1e-6));
    // The 2D map: the wall at (110, 30) is taken; the hidden corner keeps the guess (free).
    let grid = grid();
    let fine = read_chunk(&m.first, &grid, ChunkKey::new(1, 0), Detail::Fine)
        .expect("reads")
        .expect("there");
    assert_eq!(fine.at(&grid, Point::new(110.1, 30.1)), Some(100));
    assert_eq!(fine.at(&grid, Point::new(95.1, 45.1)), Some(0));
    let coarse = read_chunk(&m.first, &grid, ChunkKey::new(1, 0), Detail::Coarse)
        .expect("reads")
        .expect("there");
    assert_eq!(coarse.at(&grid, Point::new(110.5, 30.5)), Some(100));
    // Stale web copies beside the changed file are gone; beside an unchanged one, kept.
    assert!(!m.first.join("ndt/1_0.pcd.gz").exists());
    assert!(!m.first.join("ndt/1_0.pcd.br").exists());
    assert!(m.source.join("ndt/1_0.pcd.gz").exists());
    assert!(m.first.join("ndt/0_0.pcd.gz").exists());
    // cells/ of the changed chunks: removed, to be made again.
    assert_eq!(
        report.cells_to_remake.iter().copied().collect::<Vec<_>>(),
        [ChunkKey::new(1, 0), ChunkKey::new(2, 0)]
    );
    assert!(!m.first.join("cells/1_0.bin").exists());
    assert!(m.first.join("cells/0_0.bin").exists());
    let _ = fs::remove_dir_all(m.root);
}

#[test]
fn the_labels_a_person_checked_are_added_and_the_record_written() {
    let (m, _) = made("labels");
    let text = fs::read_to_string(m.first.join("objects/1_0.yaml")).expect("there");
    let file: ObjectsFile = serde_saphyr::from_str(&text).expect("reads");
    let ids: Vec<(u64, ObjectSource)> = file.objects.iter().map(|o| (o.id, o.source)).collect();
    // OpenStreetMap's 5 stays; the person's label is 6 (after the folder's highest, 5),
    // `source: passes`; the unchecked label and the one outside the footprint are not in.
    assert_eq!(ids, [(5, ObjectSource::Map), (6, ObjectSource::Passes)]);
    assert_eq!(file.objects[1].class, ObjectClass::ParkedCar);
    let manifest = Manifest::read(&m.first).expect("reads");
    assert_eq!(manifest.skipped.get("lamps"), Some(&1));
    let voxel_files = fs::read_dir(m.first.join("voxels"))
        .expect("voxels/")
        .filter_map(Result::ok)
        .filter(|e| e.path().extension().is_some_and(|x| x == "bin"))
        .count();
    assert_eq!(manifest.skipped.get("voxels"), Some(&voxel_files));
    assert_eq!(
        manifest.skipped.get("cells"),
        Some(&2),
        "two left to remake"
    );
    assert!(
        manifest.extra.contains_key("made_by"),
        "an unknown key is kept"
    );
    assert_eq!(manifest.datum, Some([45.386, -75.696]));
    let [record] = &manifest.joined[..] else {
        panic!("one record: {:?}", manifest.joined);
    };
    assert_eq!(record.area, "lot:P4");
    assert_eq!(
        record.drives,
        ["2026-12-20_campus_1", "2026-12-20_campus_2"]
    );
    assert_eq!(record.from, "chunks");
    assert_eq!(record.footprint, lot().1);
    assert!(!m.first.join("approval.yaml").exists());
    let _ = fs::remove_dir_all(m.root);
}

#[test]
fn a_second_join_replaces_the_first() {
    let (m, _) = made("second");
    let drive = m.root.join("lot-again");
    fs::create_dir_all(&drive).expect("a folder");
    area(&drive, 3.0, 112.0);
    let (id, footprint) = lot();
    let map = AreaMap::read(&drive).expect("reads");
    let second = next_folder(&m.first).expect("a name");
    assert_eq!(
        second.file_name().and_then(|n| n.to_str()),
        Some("chunks-2")
    );
    join(&Join {
        source: &m.first,
        out: &second,
        area: &id,
        footprint: &footprint,
        map: &map,
        baked: "2026-12-22T10:00Z".into(),
    })
    .expect("joins");
    let points = read_pcd(&Layer::Ndt.path(&second, ChunkKey::new(1, 0)));
    assert!(points.iter().any(|p| p.z == 3.0));
    assert!(
        !points.iter().any(|p| p.z == 2.0),
        "the first join's points are gone"
    );
    let text = fs::read_to_string(second.join("objects/1_0.yaml")).expect("there");
    let file: ObjectsFile = serde_saphyr::from_str(&text).expect("reads");
    let ids: Vec<u64> = file.objects.iter().map(|o| o.id).collect();
    assert_eq!(ids, [5, 7], "the first join's object 6 replaced by 7");
    let manifest = Manifest::read(&second).expect("reads");
    assert_eq!(manifest.joined.len(), 2);
    assert_eq!(manifest.joined[1].from, "chunks-1");
    // The first join's folder is as it was.
    assert!(read_pcd(&Layer::Ndt.path(&m.first, ChunkKey::new(1, 0)))
        .iter()
        .any(|p| p.z == 2.0));
    let _ = fs::remove_dir_all(m.root);
}

#[test]
fn a_join_never_writes_over_a_folder() {
    let (m, _) = made("exists");
    let drive = m.root.join("lot");
    let (id, footprint) = lot();
    let map = AreaMap::read(&drive).expect("reads");
    let err = join(&Join {
        source: &m.source,
        out: &m.first,
        area: &id,
        footprint: &footprint,
        map: &map,
        baked: String::new(),
    })
    .expect_err("refused");
    assert!(matches!(err, JoinError::Exists(_)), "{err}");
    let _ = fs::remove_dir_all(m.root);
}

#[test]
fn a_joined_chunks_voxels_match_its_ndt() {
    let (m, report) = made("voxels");
    assert!(!report.voxels_remade.is_empty());
    // The whole layer baked afresh from the joined folder's ndt/: every file the same.
    let fresh = m.root.join("fresh");
    bake_voxels(&all_ndt(&m.first), &fresh);
    let joined = snapshot(&m.first.join("voxels"));
    let want = snapshot(&fresh);
    let bins: BTreeMap<_, _> = joined
        .iter()
        .filter(|(p, _)| p.extension().is_some_and(|x| x == "bin"))
        .collect();
    assert_eq!(bins.len(), want.len(), "the same files");
    for (rel, bytes) in &want {
        assert_eq!(bins.get(rel), Some(&bytes), "{} differs", rel.display());
    }
    // The folder joined from keeps the guess's voxels: a remade file never went through
    // a hard link.
    let guess_voxels = snapshot(&m.source.join("voxels"));
    let mut differ = 0;
    for key in &report.voxels_remade {
        let rel = PathBuf::from(format!("{}_{}.bin", key.0, key.1));
        if guess_voxels.get(&rel) != joined.get(&rel) {
            differ += 1;
        }
    }
    assert!(differ > 0, "the remade chunks hold the drives");
    for (rel, bytes) in &guess_voxels {
        let key = rel.file_stem().and_then(|s| s.to_str()).unwrap_or_default();
        let remade = report
            .voxels_remade
            .iter()
            .any(|k| key.trim_end_matches(".bin") == format!("{}_{}", k.0, k.1));
        if !remade {
            assert_eq!(joined.get(rel), Some(bytes), "{} kept", rel.display());
        }
    }
    let _ = fs::remove_dir_all(m.root);
}

#[test]
fn the_first_join_moves_chunks_to_chunks_0_and_joins_through_the_link() {
    // As tile-join does with --tiles <map>/chunks, on a copy (never the real campus).
    let root = scratch("first-join");
    let source = root.join("chunks");
    guess(&source);
    let before = snapshot(&source);
    assert!(map_tiles::link::adopt(&root).expect("the first move"));
    assert_eq!(
        snapshot(&root.join("chunks-0")).len(),
        before.len() + 1,
        "+ approval.yaml"
    );
    let drive = root.join("lot");
    fs::create_dir_all(&drive).expect("a folder");
    area(&drive, 2.0, 110.0);
    let (id, footprint) = lot();
    let map = AreaMap::read(&drive).expect("reads");
    let out = next_folder(&source).expect("a name");
    assert_eq!(
        out,
        root.join("chunks-1").canonicalize().unwrap_or(out.clone())
    );
    let report = join(&Join {
        source: &source,
        out: &out,
        area: &id,
        footprint: &footprint,
        map: &map,
        baked: "2026-12-21T15:02Z".into(),
    })
    .expect("joins");
    assert_eq!(report.record.from, "chunks-0", "the link resolved");
    assert!(
        !out.join("approval.yaml").exists(),
        "a join is not approved"
    );
    assert!(
        map_tiles::link::linked(&root).is_some_and(|p| p.ends_with("chunks-0")),
        "the link moves only on Approve"
    );
    let _ = fs::remove_dir_all(root);
}
