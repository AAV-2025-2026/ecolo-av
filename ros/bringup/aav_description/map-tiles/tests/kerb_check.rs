//! The kerb check (the lane layer plan, step 8b), with made-up measured kerbs.

use lanelet_map::yaml::{LaneItem, LineItem};
use lanelet_map::{LaneLayer, Paint};
use map_tiles::kerb_check::{check, check_folder, read_kerbs, Kerb, KerbWarning, KERB_REACH};

/// One lane east along y = 0, 50 m: a kerb on its right at y = -1.75, paint on its left.
fn layer() -> LaneLayer {
    let line = |id, paint, y: f64| LineItem {
        id,
        paint,
        points: vec![[0.0, y], [50.0, y]],
    };
    LaneLayer {
        lines: vec![line(1, Paint::Kerb, -1.75), line(2, Paint::Solid, 1.75)],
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

fn kerb(id: i64, points: Vec<[f64; 2]>) -> Kerb {
    Kerb {
        id,
        area: None,
        height_m: 0.14,
        drives: 3,
        points,
    }
}

#[test]
fn a_drawn_kerb_0_6_m_off_the_measured_one_warns() {
    let measured = [kerb(4, vec![[-5.0, -2.35], [55.0, -2.35]])];
    let warnings = check(&layer(), Some(&measured));
    assert_eq!(warnings.len(), 1, "{warnings:?}");
    let KerbWarning::LineOff { line, worst_m, .. } = &warnings[0] else {
        panic!("{warnings:?}");
    };
    assert_eq!(*line, 1);
    assert!((worst_m - 0.6).abs() < 1e-9);
    assert!(warnings[0].to_string().contains("0.60 m"));
}

#[test]
fn a_drawn_kerb_within_reach_is_quiet() {
    let measured = [kerb(4, vec![[-5.0, -1.95], [55.0, -1.95]])];
    const { assert!(KERB_REACH > 0.2) };
    assert!(check(&layer(), Some(&measured)).is_empty());
}

#[test]
fn a_measured_kerb_across_a_lane_warns() {
    let measured = [
        kerb(4, vec![[-5.0, -1.75], [55.0, -1.75]]),
        kerb(5, vec![[20.0, -3.0], [20.0, 3.0]]),
    ];
    let warnings = check(&layer(), Some(&measured));
    assert!(
        warnings.iter().any(|w| matches!(
            w,
            KerbWarning::KerbAcrossLane { kerb: 5, lane: 10, at } if (at[0] - 20.0).abs() < 1e-9
        )),
        "{warnings:?}"
    );
}

#[test]
fn no_kerbs_folder_gives_no_warning() {
    let dir = std::env::temp_dir().join(format!("kerb-check-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    assert_eq!(read_kerbs(&dir).unwrap(), None);
    assert!(check_folder(&dir, &layer()).unwrap().is_empty());
    assert!(check(&layer(), None).is_empty());
    // With one: read from every tile.
    std::fs::create_dir_all(dir.join("kerbs")).unwrap();
    std::fs::write(
        dir.join("kerbs/0_0.yaml"),
        "version: 1\nkerbs:\n- {id: 4, height_m: 0.14, drives: 3, points: [[-5.0, -2.35], [55.0, -2.35]]}\n",
    )
    .unwrap();
    assert_eq!(check_folder(&dir, &layer()).unwrap().len(), 1);
}
