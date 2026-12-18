//! The lane layer's edits (the lane layer plan, step 8): saved into a new `chunks-<n+1>/`,
//! the folder opened never written, one history.

use std::fs;
use std::path::{Path, PathBuf};

use lanelet_map::yaml::{LaneItem, LineItem};
use lanelet_map::{Checks, LaneLayer, Paint};
use map_edit::lanes::{link_names, next_number, saved_from};
use map_edit::{LaneEdit, LaneEditError, LaneEditor};

/// One lane east along y = 0, 50 m, its lines 1.75 m each side.
fn layer() -> LaneLayer {
    let line = |id, y: f64| LineItem {
        id,
        paint: Paint::Solid,
        points: vec![[0.0, y], [25.0, y], [50.0, y]],
    };
    LaneLayer {
        lines: vec![line(1, -1.75), line(2, 1.75)],
        lanes: vec![LaneItem {
            id: 10,
            left: 2,
            right: 1,
            dead_end: true,
            ..LaneItem::default()
        }],
        stops: Vec::new(),
    }
}

/// campus/chunks (a real folder: the link not built yet) and campus/chunks-1 with the
/// lane layer and one other layer's file.
fn campus(name: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!("map-edit-lanes-{name}-{}", std::process::id()));
    let _ = fs::remove_dir_all(&dir);
    let manifest = "version: 3\norigin: [-64.0, -64.0]\nsize: 64.0\nnext_id: 100\njoined: []\n";
    for folder in ["chunks", "chunks-1"] {
        fs::create_dir_all(dir.join(folder).join("fine")).unwrap();
        fs::write(dir.join(folder).join("chunks.yaml"), manifest).unwrap();
    }
    fs::write(dir.join("chunks-1/fine/0_0.pgm"), "P5 not really").unwrap();
    map_tiles::write::write_layers(
        &dir.join("chunks-1"),
        &map_tiles::write::Sources {
            stops: None,
            objects: None,
            scene: None,
            lanemap: Some(&layer()),
            datum: None,
        },
    )
    .unwrap();
    dir
}

fn point_of(folder: &Path, line: i64, index: usize) -> [f64; 2] {
    let (layer, _) = LaneLayer::load(folder).unwrap();
    layer.lines.iter().find(|l| l.id == line).unwrap().points[index]
}

#[test]
fn a_moved_line_is_saved_into_the_next_folder_and_the_one_opened_stays() {
    let dir = campus("save");
    let opened = dir.join("chunks-1");
    let mut editor = LaneEditor::open(&opened).expect("the lane layer");
    editor
        .apply(LaneEdit::MovePoint {
            line: 2,
            index: 1,
            to: [25.0, 1.9],
        })
        .unwrap();
    editor
        .apply(LaneEdit::Paint {
            line: 1,
            paint: Paint::Kerb,
        })
        .unwrap();
    assert!(matches!(
        editor.apply(LaneEdit::MovePoint {
            line: 7,
            index: 0,
            to: [0.0, 0.0]
        }),
        Err(LaneEditError::NoLine(7))
    ));
    assert!(matches!(
        editor.apply(LaneEdit::MoveLine {
            line: 1,
            points: vec![[0.0, 0.0]]
        }),
        Err(LaneEditError::TooShort(1))
    ));
    assert_eq!(editor.edits().len(), 2);
    let saved = editor.save(&Checks::default()).expect("saved");
    assert_eq!(saved, dir.join("chunks-2"));
    assert_eq!(point_of(&saved, 2, 1), [25.0, 1.9]);
    assert_eq!(
        point_of(&opened, 2, 1),
        [25.0, 1.75],
        "the folder opened is never written"
    );
    assert_eq!(saved_from(&saved).as_deref(), Some("chunks-1"));
    // The other layers' files are shared, not written again.
    #[cfg(unix)]
    {
        use std::os::unix::fs::MetadataExt;
        let ino = |p: PathBuf| fs::metadata(p).unwrap().ino();
        assert_eq!(
            ino(opened.join("fine/0_0.pgm")),
            ino(saved.join("fine/0_0.pgm"))
        );
    }
    let manifest = map_tiles::Manifest::read(&saved).unwrap();
    let opened_manifest = map_tiles::Manifest::read(&opened).unwrap();
    assert_eq!(
        manifest.layers.get(&map_tiles::Layer::Lanemap),
        opened_manifest.layers.get(&map_tiles::Layer::Lanemap)
    );
    assert_eq!(manifest.next_id, Some(100), "never lowered");
    // The next save goes one further; never over a folder.
    assert_eq!(next_number(&dir), 3);
    assert_eq!(
        editor.save(&Checks::default()).unwrap(),
        dir.join("chunks-3")
    );
    // Undo takes the last edit back.
    assert!(matches!(
        editor.undo(),
        Some(LaneEdit::Paint { line: 1, .. })
    ));
    assert_eq!(editor.layer().lines[0].paint, Paint::Solid);
}

#[test]
fn a_save_after_the_link_moved_or_with_a_validator_error_is_refused() {
    let dir = campus("refused");
    let opened = dir.join("chunks-1");
    let mut editor = LaneEditor::open(&opened).unwrap();
    // The left line dragged across the right one: lines crossing. Nothing written.
    editor
        .apply(LaneEdit::MoveLine {
            line: 2,
            points: vec![[0.0, 1.75], [50.0, -5.0]],
        })
        .unwrap();
    assert!(matches!(
        editor.save(&Checks {
            min_width: 0.0,
            turning_radius: 0.0
        }),
        Err(LaneEditError::Invalid(_))
    ));
    assert!(!dir.join("chunks-2").exists());
    editor.undo();
    // The link now names another folder (Approve moved it): one history.
    let before = link_names(&opened);
    fs::rename(dir.join("chunks"), dir.join("chunks-0")).unwrap();
    #[cfg(unix)]
    std::os::unix::fs::symlink(dir.join("chunks-1"), dir.join("chunks")).unwrap();
    assert_ne!(link_names(&opened), before);
    let refused = editor.save(&Checks::default());
    assert!(
        matches!(refused, Err(LaneEditError::LinkMoved { .. })),
        "{refused:?}"
    );
    assert!(refused.unwrap_err().to_string().contains("open it again"));
}

#[test]
fn a_save_through_the_link_names_the_real_folder_and_is_not_approved() {
    let dir = campus("through-link");
    map_tiles::link::write_approval(&dir.join("chunks-1"), "Ben", "2026-12-21T15:02Z").unwrap();
    map_tiles::link::point(&dir, "chunks-1").unwrap();
    let mut editor = LaneEditor::open(&dir.join("chunks")).expect("through the link");
    editor
        .apply(LaneEdit::MovePoint {
            line: 2,
            index: 1,
            to: [25.0, 1.9],
        })
        .unwrap();
    let out = editor.save(&Checks::default()).expect("saved");
    assert!(out.ends_with("chunks-2"));
    assert_eq!(saved_from(&out).as_deref(), Some("chunks-1"));
    assert!(
        !out.join("approval.yaml").exists(),
        "a new folder is not approved"
    );
    assert!(dir.join("chunks-1/approval.yaml").exists());
    let _ = fs::remove_dir_all(dir);
}
