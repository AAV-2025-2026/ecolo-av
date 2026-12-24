//! The link `maps/campus/chunks` (the map joiner, §6): the first move, pointing only at an
//! approved folder, and Approve's one-history rule. Each test makes its own small campus in
//! a temp folder, never the real one.

use std::fs;
use std::path::{Path, PathBuf};

use map_tiles::link::{self, LinkError};

fn scratch(name: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!("map-tiles-link-{name}-{}", std::process::id()));
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).expect("a scratch folder");
    dir
}

/// A small tiles folder; `from`: a join record made from that folder.
fn tiles(dir: &Path, from: Option<&str>) {
    fs::create_dir_all(dir.join("ndt")).expect("a folder");
    fs::write(dir.join("ndt/0_0.pcd"), "points").expect("w");
    let mut text = String::from("version: 3\norigin: [0.0, 0.0]\nsize: 64.0\nlayers: {ndt: 1}\n");
    if let Some(from) = from {
        text.push_str(&format!(
            "joined:\n- area: lot:P4\n  footprint: {{ring: [[0, 0], [1, 0], [1, 1]]}}\n  \
             moved: {{x_m: 0, y_m: 0, yaw_deg: 0, about: [0, 0]}}\n  baked: 2026-12-21T15:02Z\n  \
             from: {from}\n"
        ));
    }
    fs::write(dir.join("chunks.yaml"), text).expect("w");
}

#[test]
fn the_first_move_makes_the_link() {
    let root = scratch("first");
    tiles(&root.join("chunks"), None);
    assert!(!link::is_link(&root));
    assert!(link::adopt(&root).expect("moves"));
    assert!(link::is_link(&root));
    assert_eq!(
        fs::read_link(root.join("chunks")).expect("a link"),
        PathBuf::from("chunks-0"),
        "relative, so the folder can move"
    );
    assert_eq!(
        fs::read_to_string(root.join("chunks/ndt/0_0.pcd")).expect("through the link"),
        "points"
    );
    let approved = link::approval(&root.join("chunks-0"))
        .expect("reads")
        .expect("approved");
    assert_eq!(approved.approved_by, link::IN_USE_BEFORE);
    assert!(!link::adopt(&root).expect("once"), "once only");
    // A chunks-0 already there: refused, nothing moved.
    let other = scratch("first-there");
    tiles(&other.join("chunks"), None);
    tiles(&other.join("chunks-0"), None);
    assert!(matches!(link::adopt(&other), Err(LinkError::FirstThere(_))));
    assert!(!link::is_link(&other));
    let _ = fs::remove_dir_all(root);
    let _ = fs::remove_dir_all(other);
}

#[test]
fn the_link_names_only_an_approved_folder() {
    let root = scratch("point");
    tiles(&root.join("chunks"), None);
    tiles(&root.join("chunks-1"), Some("chunks"));
    assert!(matches!(
        link::point(&root, "chunks-1"),
        Err(LinkError::NotApproved(_))
    ));
    assert!(!link::is_link(&root), "a refusal changes nothing");
    link::write_approval(&root.join("chunks-1"), "Ben", "2026-12-21T15:02Z").expect("w");
    link::point(&root, "chunks-1").expect("points");
    assert!(link::linked(&root).is_some_and(|p| p.ends_with("chunks-1")));
    // Undo (CUJ 3).
    link::point(&root, "chunks-0").expect("points back");
    assert!(link::linked(&root).is_some_and(|p| p.ends_with("chunks-0")));
    assert!(matches!(
        link::point(&root, "elsewhere"),
        Err(LinkError::NotNumbered(_))
    ));
    let _ = fs::remove_dir_all(root);
}

#[test]
fn approve_moves_the_link_and_refuses_a_stale_from() {
    let root = scratch("approve");
    tiles(&root.join("chunks"), None);
    // Two joins baked from the same folder (the real chunks/, before the first move).
    tiles(&root.join("chunks-1"), Some("chunks"));
    tiles(&root.join("chunks-2"), Some("chunks"));
    assert!(matches!(
        link::approve(&root.join("chunks-1"), " ", "t"),
        Err(LinkError::NoName)
    ));
    let record = link::approve(&root.join("chunks-1"), "Ben", "2026-12-21T15:02Z").expect("ok");
    assert_eq!(record.approved_by, "Ben");
    assert!(link::linked(&root).is_some_and(|p| p.ends_with("chunks-1")));
    assert!(root.join("chunks-0/approval.yaml").is_file());
    // The second was made from chunks-0, not what the link names now: refused.
    let err = link::approve(&root.join("chunks-2"), "Ben", "t").expect_err("stale");
    assert!(matches!(err, LinkError::Stale { .. }), "{err}");
    assert!(err.to_string().contains("re-join"));
    assert!(!root.join("chunks-2/approval.yaml").exists());
    assert!(link::linked(&root).is_some_and(|p| p.ends_with("chunks-1")));
    assert!(matches!(
        link::approve(&root.join("chunks-1"), "Ben", "t"),
        Err(LinkError::Approved(_))
    ));
    // A folder with no record of where it came from.
    tiles(&root.join("chunks-3"), None);
    assert!(matches!(
        link::approve(&root.join("chunks-3"), "Ben", "t"),
        Err(LinkError::NoFrom(_))
    ));
    let _ = fs::remove_dir_all(root);
}

#[test]
fn a_lane_save_says_where_it_came_from() {
    let root = scratch("edits");
    tiles(&root.join("chunks-4"), Some("chunks-2"));
    fs::write(
        root.join("chunks-4/edits.yaml"),
        "from: chunks-3\nedits: []\n",
    )
    .expect("w");
    assert_eq!(
        link::made_from(&root.join("chunks-4")).expect("reads"),
        Some("chunks-3".to_owned()),
        "edits.yaml, the newest writer's, wins over a copied joined: record"
    );
    let _ = fs::remove_dir_all(root);
}
