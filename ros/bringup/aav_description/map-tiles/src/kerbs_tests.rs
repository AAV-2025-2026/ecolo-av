//! Steps into kerb lines: agreement between drives, the chain, the ring, the rules.

use super::*;

/// Steps every 0.1 m along y = `y` (a band 0.3 m deep behind it), x from `x0` to `x1`.
fn band(x0: f64, x1: f64, y: f64, h: f64) -> Vec<Step> {
    let n = ((x1 - x0) / 0.1).round() as usize;
    (0..=n)
        .flat_map(|i| {
            let x = x0 + 0.1 * i as f64;
            [0.0, 0.1, 0.2].map(|dy| Step {
                at: [x, y + dy],
                height_m: h,
            })
        })
        .collect()
}

fn near_line(p: [f64; 2], y: f64, within: f64) -> bool {
    (p[1] - y).abs() <= within
}

#[test]
fn pose_then_matches_slam_maps_compose() {
    let a = Pose::new(1.0, 2.0, std::f64::consts::FRAC_PI_2);
    let c = a.then(Pose::new(3.0, 0.0, 0.1));
    assert!((c.x - 1.0).abs() < 1e-12 && (c.y - 5.0).abs() < 1e-12);
    assert!((c.yaw - (std::f64::consts::FRAC_PI_2 + 0.1)).abs() < 1e-12);
}

#[test]
fn one_drive_alone_makes_no_kerb() {
    let shape = KerbShape::default();
    assert!(agreed(&[band(0.0, 20.0, 3.0, 0.15)], &shape).is_empty());
    assert!(agreed(&[band(0.0, 20.0, 3.0, 0.15), Vec::new()], &shape).is_empty());
}

#[test]
fn two_drives_agree_only_where_both_saw() {
    let shape = KerbShape::default();
    // Drive 2 saw the kerb 0.1 m off, and only from x 10 on; and a grass edge alone.
    let mut second = band(10.0, 20.0, 3.1, 0.15);
    second.extend(band(0.0, 20.0, -6.0, 0.12));
    let kept = agreed(&[band(0.0, 20.0, 3.0, 0.15), second], &shape);
    assert!(!kept.is_empty());
    assert!(kept
        .iter()
        .all(|a| a.step.at[0] >= 9.79 && a.step.at[1] > 0.0));
    assert!(kept.iter().all(|a| a.drives == [0, 1]));
}

#[test]
fn a_straight_kerb_is_one_straight_line() {
    let shape = KerbShape::default();
    let kept = agreed(
        &[band(0.0, 20.0, 3.0, 0.15), band(0.0, 20.0, 3.05, 0.17)],
        &shape,
    );
    let found = lines(&kept, &shape);
    assert_eq!(found.len(), 1, "{found:?}");
    let k = &found[0];
    assert!(k.points.len() <= 4, "simplified: {:?}", k.points);
    assert!(k.length() > 18.5, "{}", k.length());
    assert!(
        k.points.iter().all(|p| near_line(*p, 3.0, 0.2)),
        "{:?}",
        k.points
    );
    assert_eq!(k.drives, 2);
    assert!((0.15..=0.17).contains(&k.height_m));
}

#[test]
fn two_kerbs_apart_are_two_lines_and_a_patch_is_dropped() {
    let shape = KerbShape::default();
    let mut a = band(0.0, 20.0, 3.0, 0.15);
    a.extend(band(0.0, 20.0, -3.0, 0.15));
    a.extend(band(40.0, 40.5, 0.0, 0.15));
    let found = lines(&agreed(&[a.clone(), a], &shape), &shape);
    assert_eq!(found.len(), 2, "{found:?}");
    assert!(found.iter().any(|k| near_line(k.middle(), 3.1, 0.2)));
    assert!(found.iter().any(|k| near_line(k.middle(), -2.9, 0.2)));
}

#[test]
fn a_lot_s_kerb_closes_on_itself() {
    let shape = KerbShape::default();
    // A circle of 10 m: a lot's kerb all round.
    let ring: Vec<Step> = (0..630)
        .map(|i| {
            let a = f64::from(i) * 0.01;
            Step {
                at: [10.0 * a.cos(), 10.0 * a.sin()],
                height_m: 0.3,
            }
        })
        .collect();
    let found = lines(&agreed(&[ring.clone(), ring], &shape), &shape);
    assert_eq!(found.len(), 1, "{found:?}");
    let k = &found[0];
    assert_eq!(k.points.first(), k.points.last(), "closed");
    assert!((k.length() - 62.8).abs() < 2.0, "{}", k.length());
    assert!(k
        .points
        .iter()
        .all(|p| (p[0].hypot(p[1]) - 10.0).abs() < 0.2));
}

#[test]
fn a_line_s_middle_is_halfway_along() {
    let k = KerbLine {
        points: vec![[0.0, 0.0], [10.0, 0.0], [10.0, 10.0]],
        height_m: 0.1,
        drives: 2,
    };
    assert_eq!(k.middle(), [10.0, 0.0]);
}

#[test]
fn a_bad_shape_is_refused() {
    let bad = KerbShape {
        link_m: 0.2,
        ..KerbShape::default()
    };
    assert!(matches!(bad.checked(), Err(KerbShapeError::Link { .. })));
    let none = KerbShape {
        min_drives: 0,
        ..KerbShape::default()
    };
    assert_eq!(none.checked(), Err(KerbShapeError::NoDrives));
    assert!(KerbShape::default().checked().is_ok());
}
