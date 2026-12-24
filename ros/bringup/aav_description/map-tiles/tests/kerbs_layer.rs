//! The `kerbs/` layer written (`kerb-bake`, the map joiner's step 9): the area's own kerbs
//! replaced, ids never reused, an approved folder refused, a hard link never written through.

use std::fs;
use std::path::PathBuf;

use map_chunks::{Grid, Point};
use map_tiles::kerb_check::read_kerbs;
use map_tiles::kerbs::{layer, KerbLine};
use map_tiles::Manifest;

fn tiles(name: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!("kerbs-layer-{name}-{}", std::process::id()));
    fs::remove_dir_all(&dir).ok();
    fs::create_dir_all(&dir).expect("dir");
    let grid = Grid::new(Point::new(0.0, 0.0), 64.0).expect("grid");
    Manifest::new(grid).write(&dir).expect("manifest");
    dir
}

fn line(x0: f64, x1: f64, y: f64) -> KerbLine {
    KerbLine {
        points: vec![[x0, y], [x1, y]],
        height_m: 0.2987,
        drives: 2,
    }
}

#[test]
fn each_kerb_lives_in_its_middle_s_chunk() {
    let dir = tiles("home");
    // 10-120 m: its middle (65 m) is in chunk 1_0, though it starts in 0_0.
    let w = layer::write(
        &dir,
        "lot:A",
        &[line(10.0, 120.0, 5.0), line(1.0, 3.0, 70.0)],
    )
    .expect("written");
    assert_eq!((w.added, w.replaced), (2, 0));
    let one = fs::read_to_string(dir.join("kerbs/1_0.yaml")).expect("1_0");
    assert!(
        one.contains("id: 1") && one.contains("area: lot:A") && one.contains("height_m: 0.299")
    );
    assert!(dir.join("kerbs/0_1.yaml").is_file());
    assert!(!dir.join("kerbs/0_0.yaml").exists());
    fs::remove_dir_all(&dir).ok();
}

#[test]
fn baking_an_area_again_replaces_only_its_own() {
    let dir = tiles("again");
    layer::write(&dir, "lot:A", &[line(1.0, 9.0, 5.0)]).expect("A");
    layer::write(&dir, "lot:B", &[line(1.0, 9.0, 20.0)]).expect("B");
    let w =
        layer::write(&dir, "lot:A", &[line(1.0, 9.0, 6.0), line(1.0, 9.0, 30.0)]).expect("A again");
    assert_eq!((w.added, w.replaced), (2, 1));
    let kerbs = read_kerbs(&dir).expect("reads").expect("a folder");
    let mut ids: Vec<(i64, String)> = kerbs
        .iter()
        .map(|k| (k.id, k.area.clone().unwrap_or_default()))
        .collect();
    ids.sort();
    // A's first kerb (id 1) gone, B's (2) kept, A's new ones after the highest.
    assert_eq!(
        ids,
        [
            (2, "lot:B".into()),
            (3, "lot:A".into()),
            (4, "lot:A".into())
        ]
    );
    fs::remove_dir_all(&dir).ok();
}

#[test]
fn an_area_with_no_kerbs_left_removes_the_file() {
    let dir = tiles("empty");
    layer::write(&dir, "lot:A", &[line(1.0, 9.0, 5.0)]).expect("A");
    fs::write(dir.join("kerbs/0_0.yaml.gz"), b"stale").expect("gz");
    layer::write(&dir, "lot:A", &[]).expect("A, nothing");
    assert!(!dir.join("kerbs/0_0.yaml").exists());
    assert!(
        !dir.join("kerbs/0_0.yaml.gz").exists(),
        "the stale web copy went too"
    );
    fs::remove_dir_all(&dir).ok();
}

#[test]
fn an_approved_folder_is_never_written() {
    let dir = tiles("approved");
    fs::write(dir.join("approval.yaml"), "approved_by: x\n").expect("approval");
    let e = layer::write(&dir, "lot:A", &[line(1.0, 9.0, 5.0)]).expect_err("refused");
    assert!(e.to_string().contains("approved"), "{e}");
    assert!(!dir.join("kerbs").exists());
    fs::remove_dir_all(&dir).ok();
}

#[test]
fn a_hard_linked_file_is_replaced_not_written_through() {
    let old = tiles("old");
    layer::write(&old, "lot:A", &[line(1.0, 9.0, 5.0)]).expect("old");
    let new = tiles("new");
    fs::create_dir_all(new.join("kerbs")).expect("kerbs");
    // As tile-join leaves it: the new folder's file a hard link to the old one's.
    fs::hard_link(old.join("kerbs/0_0.yaml"), new.join("kerbs/0_0.yaml")).expect("link");
    let before = fs::read_to_string(old.join("kerbs/0_0.yaml")).expect("old file");
    layer::write(&new, "lot:A", &[line(1.0, 9.0, 7.0)]).expect("new");
    assert_eq!(
        fs::read_to_string(old.join("kerbs/0_0.yaml")).expect("old file"),
        before,
        "the folder joined from never changes"
    );
    assert!(fs::read_to_string(new.join("kerbs/0_0.yaml"))
        .expect("new file")
        .contains("7.0"));
    fs::remove_dir_all(&old).ok();
    fs::remove_dir_all(&new).ok();
}
