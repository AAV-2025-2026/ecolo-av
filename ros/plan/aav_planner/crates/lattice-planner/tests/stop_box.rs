//! The stop box (21 Dec): the planner never plans a pose the stop zone would stop at.
//!
//! The stop zone stops any forward command while an obstacle lies in its box, 1 m past the
//! front bumper and 0.2 m wider than the body each side (behind the rear bumper,
//! reversing). Each pose a plan drives through keeps that box clear, except within the
//! box's length of the goal, where the car stops anyway.

use costmap::cost::LETHAL;
use costmap::Grid;
use lattice_planner::{cusps, scenes, PlanError, Planner, Pose, Settings};

const RES: f64 = scenes::RESOLUTION;

/// An open map `w` x `h` m with lethal boxes (x0, y0, x1, y1 m), inflated as nav2.yaml's
/// global costmap.
fn map(w: f64, h: f64, boxes: &[(f64, f64, f64, f64)]) -> Grid {
    let mut grid = Grid::new((0.0, 0.0), RES, (w / RES) as usize, (h / RES) as usize, 0);
    for &(x0, y0, x1, y1) in boxes {
        for cy in (y0 / RES) as usize..(y1 / RES).ceil() as usize {
            for cx in (x0 / RES) as usize..(x1 / RES).ceil() as usize {
                grid.set(cx, cy, LETHAL);
            }
        }
    }
    scenes::inflation().apply(&mut grid);
    grid
}

/// The planner as `scenes::planner` makes it, with the stop box or without.
fn planner(reversing: bool, stop_box: bool) -> Planner {
    let settings = Settings {
        allow_reverse: reversing,
        stop_box: stop_box.then(scenes::stop_box),
        ..Settings::default()
    };
    Planner::new(
        scenes::lattice(),
        settings,
        &scenes::outline(),
        Some(&scenes::inflation()),
    )
}

/// A lethal cell's centre inside `corners` (base_link, m) placed at `p`: worked out here
/// on its own, not with the planner's check.
fn in_box(grid: &Grid, corners: &[(f64, f64)], p: &Pose) -> bool {
    let (s, c) = p.yaw.sin_cos();
    let placed: Vec<(f64, f64)> = corners
        .iter()
        .map(|&(x, y)| (p.x + x * c - y * s, p.y + x * s + y * c))
        .collect();
    let side = |a: (f64, f64), b: (f64, f64), q: (f64, f64)| {
        (b.0 - a.0) * (q.1 - a.1) - (b.1 - a.1) * (q.0 - a.0)
    };
    (0..grid.height).any(|cy| {
        (0..grid.width).any(|cx| {
            if grid.get(cx, cy) != LETHAL {
                return false;
            }
            let q = (
                grid.origin_x + (cx as f64 + 0.5) * RES,
                grid.origin_y + (cy as f64 + 0.5) * RES,
            );
            let signs: Vec<f64> = (0..placed.len())
                .map(|i| side(placed[i], placed[(i + 1) % placed.len()], q))
                .collect();
            signs.iter().all(|&v| v >= 0.0) || signs.iter().all(|&v| v <= 0.0)
        })
    })
}

/// The poses of `plan` (raw, the search's own) whose stop box, ahead or behind as the car
/// drives there, holds an obstacle; those within the box's 1 m (plus a cell) of `goal`
/// let off, as the planner lets them off.
fn stopped_at(grid: &Grid, poses: &[Pose], goal: &Pose) -> Vec<Pose> {
    let boxes = scenes::stop_box();
    poses
        .windows(2)
        .filter(|w| (w[1].x - goal.x).hypot(w[1].y - goal.y) > 1.0 + RES)
        .filter_map(|w| {
            let (a, b) = (w[0], w[1]);
            let backwards = (b.x - a.x) * b.yaw.cos() + (b.y - a.y) * b.yaw.sin() < 0.0;
            let corners = if backwards {
                &boxes.backward
            } else {
                &boxes.forward
            };
            in_box(grid, corners, &b).then_some(b)
        })
        .collect()
}

/// A road 20 m wide (no walls), a parked car (4 m x 2 m) on the car's line at x 30..34.
fn parked() -> Grid {
    map(60.0, 20.0, &[(30.0, 9.0, 34.0, 11.0)])
}

#[test]
fn round_a_parked_car_the_plan_pulls_out_before_the_box_reaches_it() {
    let grid = parked();
    let goal = Pose::new(50.0, 10.0, 0.0);
    // From 7 m behind its bumper there is room to pull out.
    let start = Pose::new(21.0, 10.0, 0.0);
    for reversing in [false, true] {
        let plan = planner(reversing, true)
            .plan(&grid, &start, &goal, &|| false)
            .expect("a way round");
        let hit = stopped_at(&grid, &plan.raw, &goal);
        assert!(hit.is_empty(), "reversing {reversing}: stopped at {hit:?}");
        assert_eq!(
            cusps(&plan.raw),
            0,
            "reversing {reversing}: no need to back up"
        );
    }
}

#[test]
fn too_close_behind_a_parked_car_it_backs_up_first_or_finds_no_path() {
    let grid = parked();
    let goal = Pose::new(50.0, 10.0, 0.0);
    // The bumper 2.25 m behind the parked car: the outline alone just fits a swerve from
    // here (from 2.0-2.5 m; nearer, no forward path at all; from 2.75 m the swerve
    // clears the box too), but no turn of the car's radius gets the box past it.
    let start = Pose::new(30.0 - 2.25 - scenes::CAR[0].0, 10.0, 0.0);
    // Without the box the planner swerves late: the stop zone would hold the car.
    let late = planner(false, false)
        .plan(&grid, &start, &goal, &|| false)
        .expect("the outline alone fits a late swerve");
    assert!(
        !stopped_at(&grid, &late.raw, &goal).is_empty(),
        "the late swerve should be one the stop zone stops"
    );
    // With it, forwards only: no path. The navigator's recovery backs the car up.
    let forward = planner(false, true).plan(&grid, &start, &goal, &|| false);
    assert!(
        matches!(
            forward,
            Err(PlanError::NoValidPath | PlanError::StartOccupied | PlanError::Timeout)
        ),
        "{forward:?}"
    );
    // Reversing: it backs up first, then pulls out with the box clear all the way.
    let plan = planner(true, true)
        .plan(&grid, &start, &goal, &|| false)
        .expect("back up, then round");
    assert!(cusps(&plan.raw) >= 1, "backs up first");
    let first = plan
        .raw
        .iter()
        .find(|p| (p.x - start.x).hypot(p.y - start.y) > 0.5)
        .expect("it moves");
    assert!(first.x < start.x, "its first move is backwards: {first:?}");
    let hit = stopped_at(&grid, &plan.raw, &goal);
    assert!(hit.is_empty(), "stopped at {hit:?}");
}

#[test]
fn on_an_open_road_the_plan_is_the_same_as_without_the_box() {
    for scene in scenes::all()
        .into_iter()
        .filter(|s| ["straight", "u-turn"].contains(&s.name))
    {
        for reversing in [false, true] {
            let with =
                planner(reversing, true).plan(&scene.grid, &scene.start, &scene.goal, &|| false);
            let without =
                planner(reversing, false).plan(&scene.grid, &scene.start, &scene.goal, &|| false);
            let (with, without) = (with.expect("a path"), without.expect("a path"));
            assert_eq!(
                with.raw, without.raw,
                "{} (reversing {reversing})",
                scene.name
            );
        }
    }
}

#[test]
fn a_goal_half_a_metre_before_a_wall_is_still_reached() {
    // A wall across the road; the goal leaves the front bumper 0.5 m short of it, inside
    // the stop box's 1 m: the box is let off within its own length of the goal.
    let grid = map(60.0, 20.0, &[(40.0, 0.0, 41.0, 20.0)]);
    let goal = Pose::new(40.0 - 0.5 - scenes::CAR[0].0, 10.0, 0.0);
    let start = Pose::new(20.0, 10.0, 0.0);
    for reversing in [false, true] {
        let plan = planner(reversing, true)
            .plan(&grid, &start, &goal, &|| false)
            .expect("the goal is reached");
        let last = *plan.poses.last().expect("poses");
        assert!(
            (last.x - goal.x).hypot(last.y - goal.y) < 0.3,
            "ends at {last:?}"
        );
        assert_eq!(cusps(&plan.raw), 0, "straight in");
    }
}

#[test]
fn the_lot_tour_still_plans_with_the_box() {
    let lot = scenes::map("example_lot").expect("the lot's map, in git");
    let mut from = scenes::LOT_START;
    for &(name, x, y, deg) in &scenes::LOT_TOUR {
        let goal = Pose::new(x, y, deg.to_radians());
        for reversing in [false, true] {
            let plan = planner(reversing, true).plan(&lot, &from, &goal, &|| false);
            let plan = plan.unwrap_or_else(|e| panic!("{name} (reversing {reversing}): {e}"));
            let hit = stopped_at(&lot, &plan.raw, &goal);
            assert!(hit.is_empty(), "{name}: stopped at {hit:?}");
        }
        from = goal;
    }
}

/// The campus tour from lot P4 (aisles with corners of 1.3-1.8 m radius), when `pixi run
/// campus` has made its map; else it says so and passes.
#[test]
fn the_campus_tour_out_of_lot_p4_still_plans_with_the_box() {
    let campus = match scenes::campus() {
        Ok(c) => c,
        Err(why) => {
            eprintln!("campus left out ({why}): pixi run campus makes its map");
            return;
        }
    };
    let mut from = scenes::CAMPUS_START;
    for &(name, x, y, deg) in &scenes::CAMPUS_TOUR {
        let goal = Pose::new(x, y, deg.to_radians());
        for reversing in [false, true] {
            let with = planner(reversing, true).plan(&campus, &from, &goal, &|| false);
            let without = planner(reversing, false).plan(&campus, &from, &goal, &|| false);
            match (&with, &without) {
                (Ok(_), _) => {}
                (Err(e), Ok(_)) => panic!("{name} (reversing {reversing}): the box loses it: {e}"),
                (Err(_), Err(_)) => {}
            }
        }
        from = goal;
    }
}
