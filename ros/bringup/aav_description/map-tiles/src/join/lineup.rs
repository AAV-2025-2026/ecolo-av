//! Lining an area's map up before the cut: NDT onto the areas already joined round it.
//!
//! ```text
//!   ┌────────── 30 m ring ──────────┐   reference: the tiles' ndt/ points in the ring
//!   │  ┌──── the footprint ─────┐   │   that lie in an earlier join's footprint
//!   │  │                        │   │   (the OpenStreetMap guess is no reference)
//!   │  │      the area map      │   │   scan: the area map's points in the ring
//!   │  └────────────────────────┘   │
//!   └───────────────────────────────┘
//! ```
//!
//! | Check | Rule | If it fails |
//! |---|---|---|
//! | move | the best slide out to 3.5 m (a 0.5 m grid, then 0.1 m round the best; by the fit), then `ndt-core`'s matcher (2 m, then 1 m cubes) from there, turned about the area's middle | over 2 m or 3°: refused |
//! | fit | the mean distance from each moved scan point in the reference's part of the ring to its nearest reference point (2 m at most each) | over 0.3 m: refused |
//! | nothing joined in the ring (under 50 points) | the GPS fit alone; the match onto the guess is worked out and recorded, not applied | - |

use std::collections::HashMap;

use map_chunks::Point;
use ndt_core::{MapSettings, MatchSettings, Matcher, Pose2};
use serde::{Deserialize, Serialize};

use super::{Footprint, Moved};

/// The ring round a footprint the match uses (m).
pub const RING_M: f64 = 30.0;
/// The biggest move allowed (m): GPS without RTK is within about 2 m (DQ5).
pub const MOST_MOVE_M: f64 = 2.0;
/// The biggest turn allowed (degrees).
pub const MOST_TURN_DEG: f64 = 3.0;
/// The worst fit allowed (m).
pub const MOST_FIT_M: f64 = 0.3;
/// Fewer joined points than this in the ring is "nothing joined".
pub const LEAST_RING_POINTS: usize = 50;
/// A scan point's distance counts at most this in the fit (m).
pub const FIT_CAP_M: f64 = 2.0;
/// NDT's cube sizes, biggest first (the design's `[2.0, 1.0]`).
const CUBES: [f64; 2] = [2.0, 1.0];
/// The scan thinned to one point a cube this big (m), for speed.
const THIN_M: f64 = 0.5;
/// The slides tried before NDT: out to this far each way (m)...
pub const SEARCH_M: f64 = 3.5;
/// ...this far apart (m), then round the best...
pub const SEARCH_STEP_M: f64 = 0.5;
/// ...this far apart (m)...
pub const SEARCH_FINE_M: f64 = 0.1;
/// ...each scored on at most this many scan points.
const SEARCH_POINTS: usize = 400;

/// What the area map was lined up on.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum LinedUp {
    /// The areas already joined round it: the move applied.
    JoinedAreas,
    /// Nothing joined round it: the GPS fit alone, nothing applied.
    #[default]
    Gps,
}

/// The match onto the OpenStreetMap guess, when nothing joined is near: recorded only.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct OnGuess {
    /// The move NDT found.
    pub moved: Moved,
    /// Its fit (m).
    pub fit_m: f64,
}

/// The lining up's answer.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum LineUp {
    /// Lined up on joined areas: this move is applied.
    Joined {
        /// The move.
        moved: Moved,
        /// Its fit (m).
        fit_m: f64,
    },
    /// Nothing joined round it: GPS alone. The match onto the guess, if it found one.
    Gps {
        /// Recorded, not applied.
        on_guess: Option<OnGuess>,
    },
}

/// Line the area map's `scan` (its points, as placed by GPS) up on the tiles' points
/// round the footprint (`tiles`), where they lie in an `earlier` join's footprint.
///
/// # Errors
///
/// Why the join is refused: no match, a move over 2 m or 3°, or a fit over 0.3 m.
pub fn line_up(
    footprint: &Footprint,
    earlier: &[&Footprint],
    tiles: &[ndt_core::Point],
    scan: &[ndt_core::Point],
) -> Result<LineUp, String> {
    let flat = |p: &ndt_core::Point| Point::new(p.x, p.y);
    let in_ring = |p: &ndt_core::Point| {
        let reach = footprint.reach(flat(p));
        reach > 0.0 && reach <= RING_M
    };
    let joined = |p: &ndt_core::Point| earlier.iter().any(|f| f.contains(flat(p)));
    let (reference, guess): (Vec<ndt_core::Point>, Vec<ndt_core::Point>) =
        tiles.iter().filter(|p| in_ring(p)).partition(|p| joined(p));
    let scan: Vec<ndt_core::Point> = scan.iter().filter(|p| in_ring(p)).copied().collect();
    let scan = ndt_core::cloud::thin(&scan, THIN_M);
    let middle = footprint.middle();
    if reference.len() < LEAST_RING_POINTS {
        let on_guess = matched(&guess, &scan, middle, &|_| true)
            .ok()
            .map(|(moved, fit_m)| OnGuess { moved, fit_m });
        return Ok(LineUp::Gps { on_guess });
    }
    let counts = |p: &ndt_core::Point| joined(p) && in_ring(p);
    let (moved, fit_m) = matched(&reference, &scan, middle, &counts)?;
    if moved.distance() > MOST_MOVE_M || moved.yaw_deg.abs() > MOST_TURN_DEG {
        return Err(format!(
            "the area map needs a move of {:.2} m and {:.2}° to line up on the joined areas \
             round it: over {MOST_MOVE_M} m or {MOST_TURN_DEG}°",
            moved.distance(),
            moved.yaw_deg
        ));
    }
    if fit_m > MOST_FIT_M {
        return Err(format!(
            "after a move of {:.2} m and {:.2}°, the area map sits {fit_m:.2} m from the \
             joined areas round it: over {MOST_FIT_M} m",
            moved.distance(),
            moved.yaw_deg
        ));
    }
    Ok(LineUp::Joined { moved, fit_m })
}

/// The move of `scan` onto `map`, turned about `about`, and its fit (over the moved scan
/// points that `counts`).
///
/// NDT's basin is narrow on crisp walls (a wall's curve is centimetres thin), so it starts
/// from the best slide out to [`SEARCH_M`] (a [`SEARCH_STEP_M`] grid, then [`SEARCH_FINE_M`]
/// round the best), scored by the fit;
/// NDT's answer is kept when it fits no worse than that start.
fn matched(
    map: &[ndt_core::Point],
    scan: &[ndt_core::Point],
    about: Point,
    counts: &dyn Fn(&ndt_core::Point) -> bool,
) -> Result<(Moved, f64), String> {
    if map.is_empty() || scan.is_empty() {
        return Err("no points in the ring to match".into());
    }
    let near = Nearest::new(map);
    let sample: Vec<ndt_core::Point> = scan
        .iter()
        .step_by(scan.len().div_ceil(SEARCH_POINTS).max(1))
        .copied()
        .collect();
    let slide = |x_m: f64, y_m: f64| Moved {
        x_m,
        y_m,
        yaw_deg: 0.0,
        about: [about.x, about.y],
    };
    // Coarse, then fine round the best: (half width, step) in metres.
    let mut best = (0.0, 0.0);
    for (reach, step) in [(SEARCH_M, SEARCH_STEP_M), (SEARCH_STEP_M, SEARCH_FINE_M)] {
        let n = (reach / step).round() as i32;
        let (cx, cy) = best;
        best = (-n..=n)
            .flat_map(|i| (-n..=n).map(move |j| (i, j)))
            .map(|(i, j)| {
                let (x, y) = (cx + f64::from(i) * step, cy + f64::from(j) * step);
                (near.fit(&sample, &slide(x, y), counts), (x, y))
            })
            .min_by(|a, b| a.0.total_cmp(&b.0))
            .map_or(best, |(_, xy)| xy);
    }
    let start = slide(best.0, best.1);
    let start_fit = near.fit(scan, &start, counts);
    let matcher = Matcher::new_or_empty(
        map,
        &CUBES,
        MapSettings::with_cube,
        MatchSettings::default(),
    )
    .map_err(|e| format!("no NDT map in the ring: {e}"))?;
    let local: Vec<ndt_core::Point> = scan
        .iter()
        .map(|p| ndt_core::Point::new(p.x - about.x, p.y - about.y, p.z))
        .collect();
    let refined = matcher
        .align(
            &local,
            Pose2::new(about.x + start.x_m, about.y + start.y_m, 0.0),
        )
        .ok()
        .map(|found| Moved {
            x_m: found.pose.x - about.x,
            y_m: found.pose.y - about.y,
            yaw_deg: found.pose.yaw.to_degrees(),
            about: [about.x, about.y],
        })
        .map(|moved| (near.fit(scan, &moved, counts), moved));
    Ok(match refined {
        Some((fit, moved)) if fit <= start_fit => (moved, fit),
        _ => (start, start_fit),
    })
}

/// The nearest point, from a hash of [`FIT_CAP_M`] cubes.
struct Nearest {
    cubes: HashMap<[i64; 3], Vec<ndt_core::Point>>,
}

impl Nearest {
    fn key(p: &ndt_core::Point) -> [i64; 3] {
        [p.x, p.y, p.z].map(|v| (v / FIT_CAP_M).floor() as i64)
    }

    fn new(points: &[ndt_core::Point]) -> Self {
        let mut cubes: HashMap<[i64; 3], Vec<ndt_core::Point>> = HashMap::new();
        for p in points {
            cubes.entry(Self::key(p)).or_default().push(*p);
        }
        Self { cubes }
    }

    /// The mean distance from each moved scan point that `counts` to its nearest point,
    /// each at most [`FIT_CAP_M`]; the cap when none counts.
    fn fit(
        &self,
        scan: &[ndt_core::Point],
        moved: &Moved,
        counts: &dyn Fn(&ndt_core::Point) -> bool,
    ) -> f64 {
        let (sum, n) = scan
            .iter()
            .map(|p| moved.apply_3d(p))
            .filter(|p| counts(p))
            .fold((0.0, 0usize), |(sum, n), p| {
                (sum + self.distance(&p), n + 1)
            });
        if n == 0 {
            FIT_CAP_M
        } else {
            sum / n as f64
        }
    }

    /// How far `p` is from the nearest point, at most [`FIT_CAP_M`].
    fn distance(&self, p: &ndt_core::Point) -> f64 {
        let [i, j, k] = Self::key(p);
        (-1..=1)
            .flat_map(|a| (-1..=1).flat_map(move |b| (-1..=1).map(move |c| [i + a, j + b, k + c])))
            .filter_map(|key| self.cubes.get(&key))
            .flatten()
            .map(|q| (q - p).norm())
            .fold(FIT_CAP_M, f64::min)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_nearest_point_is_found_and_capped() {
        let near = Nearest::new(&[
            ndt_core::Point::new(0.0, 0.0, 0.0),
            ndt_core::Point::new(3.0, 0.0, 0.0),
        ]);
        assert!((near.distance(&ndt_core::Point::new(2.0, 0.0, 0.0)) - 1.0).abs() < 1e-12);
        assert_eq!(
            near.distance(&ndt_core::Point::new(50.0, 0.0, 0.0)),
            FIT_CAP_M
        );
    }
}
