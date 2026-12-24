//! Does the car fit here? Nav2's `GridCollisionChecker` with its footprint check.
//!
//! The quick answer first: a cell cheaper than the cost at the car's circumscribed radius
//! (`possible_collision_cost`) is too far from every obstacle for any corner to touch
//! one. Only nearer than that is the outline's edge traced over the grid.
//!
//! Ours (21 Dec): the stop zone's box too ([`StopBox`]). The stop zone stops any forward
//! command while an obstacle lies in its box ahead of the front bumper (behind the rear
//! one, reversing), so a pose the car fits at can still be one it can't drive on from:
//! a late swerve round a parked car left the bumper 0.45 m behind it, and the stop zone
//! held the car there. [`Checker::box_clear`] says whether the box the car drives into
//! is free of obstacles (lethal cells; their inflation doesn't count).

use std::f64::consts::TAU;

use costmap::cost::{INSCRIBED, LETHAL, NO_INFORMATION};
use costmap::{Grid, Inflation};

/// How many headings the outline is turned to ahead of time (Nav2's 72: every 5 degrees).
pub const OUTLINE_HEADINGS: usize = 72;

/// The car's outline, turned to every heading, and how to read the costs.
#[derive(Debug, Clone)]
pub struct Checker {
    turned: Vec<Vec<(f64, f64)>>,
    /// Below this cost the car can't touch anything (no check of the outline). None:
    /// always check the outline.
    possible_collision_cost: Option<u8>,
    allow_unknown: bool,
    /// The stop zone's boxes, ahead and behind; None: the car's outline only.
    stop_box: Option<Boxes>,
}

/// The two boxes, ready to check.
#[derive(Debug, Clone)]
struct Boxes {
    forward: BoxCheck,
    backward: BoxCheck,
}

impl Boxes {
    const fn get(&self, gear: Gear) -> &BoxCheck {
        match gear {
            Gear::Forward => &self.forward,
            Gear::Reverse => &self.backward,
        }
    }
}

/// Which way the car drives through a pose: the stop zone watches that way.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Gear {
    /// Forwards: the box ahead of the front bumper.
    Forward,
    /// Backwards: the box behind the rear bumper.
    Reverse,
}

impl Gear {
    /// Forward, or Reverse when `backwards`.
    #[must_use]
    pub const fn of(backwards: bool) -> Self {
        if backwards {
            Self::Reverse
        } else {
            Self::Forward
        }
    }
}

/// The stop zone's boxes in base_link (m), as `vehicle.stop_zone_points` and
/// `vehicle.rear_stop_zone_points` give them: each a convex polygon, corners in either
/// order round it.
#[derive(Debug, Clone, PartialEq)]
pub struct StopBox {
    /// Ahead of the front bumper: watched driving forwards.
    pub forward: Vec<(f64, f64)>,
    /// Behind the rear bumper: watched reversing.
    pub backward: Vec<(f64, f64)>,
}

/// One box, ready to check.
#[derive(Debug, Clone)]
struct BoxCheck {
    /// Corners in base_link (m), anticlockwise.
    corners: Vec<(f64, f64)>,
    /// The corners' mean (m).
    centre: (f64, f64),
    /// Below this cost under the centre no obstacle is near enough to be in the box (the
    /// inflation's cost at the box's radius plus half a cell's diagonal). None: always look.
    /// So the grid must be inflated with these settings, as the costmap always is.
    clear_below: Option<u8>,
    /// m: how far the box reaches along the car's line (its length).
    reach: f64,
}

impl BoxCheck {
    fn new(corners: &[(f64, f64)], inflation: Option<&Inflation>, resolution: f64) -> Self {
        let n = corners.len().max(1) as f64;
        let centre = (
            corners.iter().map(|c| c.0).sum::<f64>() / n,
            corners.iter().map(|c| c.1).sum::<f64>() / n,
        );
        let radius = corners
            .iter()
            .map(|c| (c.0 - centre.0).hypot(c.1 - centre.1))
            .fold(0.0, f64::max);
        let (low, high) = corners
            .iter()
            .fold((f64::MAX, f64::MIN), |(l, h), c| (l.min(c.0), h.max(c.0)));
        // Twice the signed area: negative for clockwise corners (vehicle.py's order).
        let area: f64 = corners
            .iter()
            .zip(corners.iter().cycle().skip(1))
            .map(|(a, b)| a.0 * b.1 - b.0 * a.1)
            .sum();
        let mut corners = corners.to_vec();
        if area < 0.0 {
            corners.reverse();
        }
        let far = radius + resolution * std::f64::consts::FRAC_1_SQRT_2;
        let clear_below = inflation
            .filter(|i| i.inflation_radius >= far)
            .map(|i| i.cost(far / resolution, resolution))
            .filter(|&c| c > 0);
        Self {
            corners,
            centre,
            clear_below,
            reach: if high > low { high - low } else { 0.0 },
        }
    }

    /// No lethal cell's centre inside the box, placed at (wx, wy) m facing yaw.
    fn clear(&self, grid: &Grid, wx: f64, wy: f64, yaw: f64) -> bool {
        let (s, c) = yaw.sin_cos();
        let place = |&(x, y): &(f64, f64)| (wx + x * c - y * s, wy + x * s + y * c);
        if let Some(below) = self.clear_below {
            let (cx, cy) = place(&self.centre);
            if grid
                .cell(cx, cy)
                .is_some_and(|(i, j)| grid.get(i, j) < below)
            {
                return true;
            }
        }
        let placed: Vec<(f64, f64)> = self.corners.iter().map(place).collect();
        let r = grid.resolution;
        let to_cell = |v: f64, origin: f64, cells: usize| {
            (((v - origin) / r).floor().max(0.0) as usize).min(cells)
        };
        let (lx, hx, ly, hy) = placed.iter().fold(
            (f64::MAX, f64::MIN, f64::MAX, f64::MIN),
            |(lx, hx, ly, hy), p| (lx.min(p.0), hx.max(p.0), ly.min(p.1), hy.max(p.1)),
        );
        let (x0, x1) = (
            to_cell(lx, grid.origin_x, grid.width),
            to_cell(hx, grid.origin_x, grid.width.saturating_sub(1)),
        );
        let (y0, y1) = (
            to_cell(ly, grid.origin_y, grid.height),
            to_cell(hy, grid.origin_y, grid.height.saturating_sub(1)),
        );
        if grid.width == 0 || grid.height == 0 || x0 > x1 || y0 > y1 {
            return true;
        }
        let inside = |px: f64, py: f64| {
            placed
                .iter()
                .zip(placed.iter().cycle().skip(1))
                .all(|(a, b)| (b.0 - a.0) * (py - a.1) - (b.1 - a.1) * (px - a.0) >= 0.0)
        };
        (y0..=y1).all(|cy| {
            (x0..=x1).all(|cx| {
                grid.get(cx, cy) != LETHAL
                    || !inside(
                        grid.origin_x + (cx as f64 + 0.5) * r,
                        grid.origin_y + (cy as f64 + 0.5) * r,
                    )
            })
        })
    }
}

/// One pose's answer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fit {
    /// The car fits; the cost of the cell under its origin.
    Free(u8),
    /// It doesn't.
    Blocked,
}

impl Checker {
    /// `outline`: the padded footprint, m, in base_link. `possible_collision_cost`: the
    /// inflation's cost at the circumscribed radius (None if the inflation is smaller
    /// than the car).
    #[must_use]
    pub fn new(
        outline: &[(f64, f64)],
        possible_collision_cost: Option<u8>,
        allow_unknown: bool,
    ) -> Self {
        let turned = (0..OUTLINE_HEADINGS)
            .map(|i| {
                let (s, c) = (TAU * i as f64 / OUTLINE_HEADINGS as f64).sin_cos();
                outline
                    .iter()
                    .map(|&(x, y)| (x * c - y * s, x * s + y * c))
                    .collect()
            })
            .collect();
        Self {
            turned,
            possible_collision_cost: possible_collision_cost.filter(|&c| c > 0),
            allow_unknown,
            stop_box: None,
        }
    }

    /// The same checker, also keeping the stop zone's boxes ([`Checker::box_clear`]).
    /// `inflation`: the costmap's (its cost far from the box lets most poses skip the
    /// look); `resolution`: its cells (m). None: the car's outline only.
    #[must_use]
    pub fn with_stop_box(
        mut self,
        stop_box: Option<&StopBox>,
        inflation: Option<&Inflation>,
        resolution: f64,
    ) -> Self {
        self.stop_box = stop_box.map(|b| Boxes {
            forward: BoxCheck::new(&b.forward, inflation, resolution),
            backward: BoxCheck::new(&b.backward, inflation, resolution),
        });
        self
    }

    /// m: how far the box `gear` drives into reaches (its length); None without boxes.
    #[must_use]
    pub fn box_reach(&self, gear: Gear) -> Option<f64> {
        self.stop_box.as_ref().map(|b| b.get(gear).reach)
    }

    /// The car at (x, y) in cells, facing yaw, driving `gear`: is the stop zone's box that
    /// way free of obstacles (no lethal cell's centre inside it; inflation and unknown
    /// cells don't count, as the stop zone sees only what is there)? Off the grid nothing
    /// is known: clear. True without boxes.
    #[must_use]
    pub fn box_clear(&self, grid: &Grid, x: f64, y: f64, yaw: f64, gear: Gear) -> bool {
        self.stop_box.as_ref().is_none_or(|b| {
            b.get(gear).clear(
                grid,
                grid.origin_x + x * grid.resolution,
                grid.origin_y + y * grid.resolution,
                yaw,
            )
        })
    }

    /// The car at (x, y) in cells (continuous: cell (0, 0) spans [0, 1)), facing yaw.
    #[must_use]
    pub fn fit(&self, grid: &Grid, x: f64, y: f64, yaw: f64) -> Fit {
        if x < 0.0 || y < 0.0 || x >= grid.width as f64 || y >= grid.height as f64 {
            return Fit::Blocked;
        }
        let centre = grid.get(x as usize, y as usize);
        if self.possible_collision_cost.is_some_and(|p| centre < p) {
            return Fit::Free(centre);
        }
        if centre == NO_INFORMATION && !self.allow_unknown {
            return Fit::Blocked;
        }
        if centre == INSCRIBED || centre == LETHAL {
            return Fit::Blocked;
        }
        let bin = ((yaw.rem_euclid(TAU) / TAU * OUTLINE_HEADINGS as f64).round() as usize)
            % OUTLINE_HEADINGS;
        let (wx, wy) = (
            grid.origin_x + x * grid.resolution,
            grid.origin_y + y * grid.resolution,
        );
        let worst = outline_cost(grid, &self.turned[bin], wx, wy);
        if worst == NO_INFORMATION && self.allow_unknown {
            return Fit::Free(centre);
        }
        if worst >= LETHAL {
            Fit::Blocked
        } else {
            Fit::Free(centre)
        }
    }
}

/// The highest cost under the outline's edges at (wx, wy); lethal if a corner is off the
/// grid (Nav2's `FootprintCollisionChecker::footprintCost`).
///
/// No allocation: it runs about a million times a long campus plan (TODO 152), so each
/// corner is found as its edge is traced, and the first one kept to close the outline.
fn outline_cost(grid: &Grid, turned: &[(f64, f64)], wx: f64, wy: f64) -> u8 {
    let corner = |&(x, y): &(f64, f64)| grid.cell(wx + x, wy + y);
    let Some(first) = turned.first().map(corner) else {
        return 0;
    };
    let Some(mut a) = first else {
        return LETHAL;
    };
    // Lethal is kept apart from the highest cost: unknown (255) is higher than lethal (254),
    // so with one unknown cell under the outline a max alone hid every lethal one, and
    // `allow_unknown` then let the car through a wall (audit 23 Dec; Nav2's port).
    let mut worst = 0;
    let mut lethal = false;
    for next in turned[1..].iter().map(corner).chain(std::iter::once(first)) {
        let Some(b) = next else {
            return LETHAL;
        };
        grid.raytrace(a, b, usize::MAX, 0, |c| {
            let cost = grid.data[c];
            lethal |= cost == LETHAL;
            worst = worst.max(cost);
        });
        if lethal {
            return LETHAL;
        }
        a = b;
    }
    worst
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::scenes;

    /// An open 20 m x 10 m map, one obstacle cell at (x, y) m, inflated or not.
    fn one_cell(x: f64, y: f64, inflate: bool) -> Grid {
        let r = scenes::RESOLUTION;
        let mut grid = Grid::new((0.0, 0.0), r, (20.0 / r) as usize, (10.0 / r) as usize, 0);
        grid.set((x / r) as usize, (y / r) as usize, LETHAL);
        if inflate {
            scenes::inflation().apply(&mut grid);
        }
        grid
    }

    fn checker() -> Checker {
        let i = scenes::inflation();
        Checker::new(&scenes::outline(), None, true).with_stop_box(
            Some(&scenes::stop_box()),
            Some(&i),
            scenes::RESOLUTION,
        )
    }

    #[test]
    fn an_obstacle_in_the_box_ahead_stops_forwards_only() {
        let c = checker();
        let to_cells = 1.0 / scenes::RESOLUTION;
        // The car at (5, 5) facing +x: its bumper at 6.8, the box to 7.8 m.
        let (x, y) = (5.0 * to_cells, 5.0 * to_cells);
        // The grid is inflated, as the costmap always is: the quick answer reads the
        // inflation's cost (as Nav2's outline check does).
        {
            let inflate = true;
            let ahead = one_cell(7.3, 5.4, inflate);
            assert!(!c.box_clear(&ahead, x, y, 0.0, Gear::Forward));
            assert!(c.box_clear(&ahead, x, y, 0.0, Gear::Reverse));
            // Further on, the same cell is behind it (the rear bumper at 7.8 m): reversing
            // into it is stopped.
            assert!(!c.box_clear(&ahead, 8.0 * to_cells, y, 0.0, Gear::Reverse));
            // Past the box's end, or beside it: clear.
            assert!(c.box_clear(&one_cell(8.2, 5.0, inflate), x, y, 0.0, Gear::Forward));
            assert!(c.box_clear(&one_cell(7.3, 6.0, inflate), x, y, 0.0, Gear::Forward));
        }
        assert!(c
            .box_reach(Gear::Forward)
            .is_some_and(|r| (r - 1.0).abs() < 1e-9));
        // Without boxes: always clear.
        let plain = Checker::new(&scenes::outline(), None, true);
        assert!(plain.box_clear(&one_cell(7.3, 5.0, true), x, y, 0.0, Gear::Forward));
        assert_eq!(plain.box_reach(Gear::Forward), None);
    }

    #[test]
    fn inflation_alone_is_no_obstacle() {
        // Inflation's cost reaches the box, the obstacle itself is 0.5 m past it.
        let grid = one_cell(8.3, 5.0, true);
        let to_cells = 1.0 / scenes::RESOLUTION;
        let c = checker();
        assert!(c.box_clear(&grid, 5.0 * to_cells, 5.0 * to_cells, 0.0, Gear::Forward));
    }

    #[test]
    fn a_lethal_cell_blocks_even_beside_an_unknown_one() {
        // A wall across the car's front edge, and unknown space at one front corner: the
        // unknown cell must not hide the wall (it did: 255 is over 254).
        let r = scenes::RESOLUTION;
        let to_cells = 1.0 / r;
        let mut grid = Grid::new((0.0, 0.0), r, (20.0 / r) as usize, (10.0 / r) as usize, 0);
        let c = Checker::new(&scenes::outline(), None, true);
        let (x, y) = (5.0 * to_cells, 5.0 * to_cells);
        assert!(matches!(c.fit(&grid, x, y, 0.0), Fit::Free(_)));
        // A wall band across the front edge (the bumper at about 6.8 m).
        let cells = |from: f64, to: f64| ((from / r) as usize)..((to / r) as usize);
        for i in cells(6.5, 7.2) {
            for j in cells(4.0, 6.0) {
                grid.set(i, j, LETHAL);
            }
        }
        assert!(matches!(c.fit(&grid, x, y, 0.0), Fit::Blocked));
        // Unknown cells on the right side's edge too, behind the wall: still blocked.
        for i in cells(5.0, 6.2) {
            for j in cells(3.8, 4.8) {
                grid.set(i, j, NO_INFORMATION);
            }
        }
        assert!(matches!(c.fit(&grid, x, y, 0.0), Fit::Blocked));
    }
}
