//! ① Map, live (Places as the home, step 3): the map filling in as you go. Each pass's
//! cubes are counted and every ray marks what was seen (`scene-core`'s `coverage`); across
//! the passes the page shows what is static, what moved between passes (left out of the
//! bake) and the gaps not seen yet. No ROS here: the feed hands in each cloud of cubes and
//! the car's pose.
//!
//! | Place | Frame | A pass |
//! |---|---|---|
//! | Lab | `base_link` (the car on stands: the room never moves round it) | a still stretch, people moved between passes (review M10) |
//! | Hall, Test track, Campus | `odom` (each cloud placed with the car's pose) | once round, or once down the hall and back |
//!
//! START PASS and END PASS by hand; the Hall's LEARN and the Campus's RECORD THE DRIVE
//! start and end one with their recording.

use std::time::Instant;

use scene_core::coverage::{summary, CoverPass, Look, Summary};
use serde::Serialize;

use crate::record::Place;

/// The occupied cells the page draws at most (nearest the car first).
pub const DRAWN: usize = 6000;
/// Gap cells the page draws at most.
pub const GAPS_DRAWN: usize = 3000;
/// A pass ends by itself after this many clouds (about 10 minutes at 10 Hz).
pub const MOST_CLOUDS: u32 = 6000;

/// The sensor's place (x, y) and the points, in the map's frame.
pub type Placed = ((f64, f64), Vec<[f64; 3]>);

/// The frame of a place's map.
#[must_use]
pub fn frame_of(place: Place) -> &'static str {
    match place {
        Place::Lab => "base_link",
        Place::Hall | Place::TestTrack | Place::Campus => "odom",
    }
}

/// Points in `base_link` into the map's frame: unchanged for the Lab, else by the car's
/// pose in odom (x, y, yaw). `None` when a moving place has no pose yet.
#[must_use]
pub fn placed(place: Place, points: &[[f64; 3]], pose: Option<(f64, f64, f64)>) -> Option<Placed> {
    if place == Place::Lab {
        return Some(((0.0, 0.0), points.to_vec()));
    }
    let (x, y, yaw) = pose?;
    let (s, c) = yaw.sin_cos();
    Some((
        (x, y),
        points
            .iter()
            .map(|p| [x + c * p[0] - s * p[1], y + s * p[0] + c * p[1], p[2]])
            .collect(),
    ))
}

/// What the page draws.
#[derive(Debug, Clone, Serialize, PartialEq, Default)]
pub struct MapView {
    pub place: Option<Place>,
    pub frame: &'static str,
    /// The pass recording now (1, 2...), or `None`.
    pub recording: Option<usize>,
    pub passes_done: usize,
    pub clouds: u32,
    /// m: the occupied cells' side, and the seen grid's.
    pub resolution: f64,
    pub seen_resolution: f64,
    /// Each drawn cell: x, y (its corner, m) and its look: 0 static, 1 once, 2 moved.
    pub cells: Vec<[f64; 3]>,
    /// The gaps' corners (m).
    pub gaps: Vec<[f64; 2]>,
    pub gap_count: usize,
    /// 0 to 1.
    pub static_share: f64,
    pub moved_groups: usize,
    /// The car in the map's frame, when known.
    pub car: Option<(f64, f64, f64)>,
    pub said: Option<String>,
}

/// The live map of one place.
#[derive(Debug, Default)]
pub struct Live {
    place: Option<Place>,
    done: Vec<CoverPass>,
    now: Option<(CoverPass, Instant)>,
    summary: Summary,
    said: Option<String>,
    car: Option<(f64, f64, f64)>,
}

impl Live {
    /// START PASS at `place`: a new place forgets the old one's passes.
    pub fn start_pass(&mut self, place: Place, now: Instant) {
        if self.place != Some(place) {
            self.done.clear();
            self.summary = Summary::default();
        }
        self.place = Some(place);
        if self.now.is_some() {
            self.said = Some("a pass is recording: END PASS first".into());
            return;
        }
        self.now = CoverPass::new(scene_core::RESOLUTION).map(|p| (p, now));
        self.said = Some(format!("pass {} recording", self.done.len() + 1));
    }

    /// END PASS: kept when it heard any cloud.
    pub fn end_pass(&mut self) {
        let Some((p, _)) = self.now.take() else {
            return;
        };
        if p.clouds() == 0 {
            self.said = Some("the pass heard no lidar: not kept".into());
            return;
        }
        self.done.push(p);
        self.said = Some(format!("pass {} kept", self.done.len()));
        self.refresh();
    }

    /// START AGAIN: every pass forgotten.
    pub fn clear(&mut self) {
        self.done.clear();
        self.now = None;
        self.summary = Summary::default();
        self.said = Some("the passes forgotten".into());
    }

    /// Recording a pass now.
    #[must_use]
    pub fn recording(&self) -> bool {
        self.now.is_some()
    }

    /// One cloud of cubes (`base_link`), and the car's pose in odom.
    pub fn add(&mut self, points: &[[f64; 3]], pose: Option<(f64, f64, f64)>) {
        let Some(place) = self.place else {
            return;
        };
        self.car = if place == Place::Lab {
            Some((0.0, 0.0, 0.0))
        } else {
            pose
        };
        let Some((p, _)) = self.now.as_mut() else {
            return;
        };
        if let Some((from, pts)) = placed(place, points, pose) {
            p.add(from, &pts);
        }
        if p.clouds() >= MOST_CLOUDS {
            self.end_pass();
        }
    }

    /// The summary again (each END PASS, and every few seconds while recording).
    pub fn refresh(&mut self) {
        let mut passes: Vec<&CoverPass> = self.done.iter().collect();
        if let Some((p, _)) = &self.now {
            passes.push(p);
        }
        self.summary = summary(&passes);
    }

    /// What the page draws.
    #[must_use]
    pub fn view(&self) -> MapView {
        let s = &self.summary;
        let (cx, cy) = self.car.map_or((0.0, 0.0), |c| (c.0, c.1));
        let r = s.resolution;
        let mut cells: Vec<[f64; 3]> = s
            .cells
            .iter()
            .map(|(&(i, j), look)| {
                let code = match look {
                    Look::Static => 0.0,
                    Look::Once => 1.0,
                    Look::Moved => 2.0,
                };
                [f64::from(i) * r, f64::from(j) * r, code]
            })
            .collect();
        let near = |x: f64, y: f64| (x - cx).hypot(y - cy);
        cells.sort_by(|a, b| near(a[0], a[1]).total_cmp(&near(b[0], b[1])));
        cells.truncate(DRAWN);
        let g = scene_core::coverage::SEEN;
        let mut gaps: Vec<[f64; 2]> = s
            .gaps
            .iter()
            .map(|&(i, j)| [f64::from(i) * g, f64::from(j) * g])
            .collect();
        gaps.sort_by(|a, b| near(a[0], a[1]).total_cmp(&near(b[0], b[1])));
        gaps.truncate(GAPS_DRAWN);
        MapView {
            place: self.place,
            frame: self.place.map_or("", frame_of),
            recording: self.now.as_ref().map(|_| self.done.len() + 1),
            passes_done: self.done.len(),
            clouds: self.now.as_ref().map_or(0, |(p, _)| p.clouds()),
            resolution: r,
            seen_resolution: g,
            cells,
            gaps,
            gap_count: s.gaps.len(),
            static_share: s.static_share,
            moved_groups: s.moved_groups,
            car: self.car,
            said: self.said.clone(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn wall() -> Vec<[f64; 3]> {
        (-20..=20)
            .map(|k| [f64::from(k) * 0.1, 3.05, 0.5])
            .collect()
    }

    #[test]
    fn the_lab_stays_in_base_link_and_others_go_to_odom() {
        let (from, pts) = placed(Place::Lab, &[[1.0, 0.0, 0.0]], None).expect("lab");
        assert_eq!(from, (0.0, 0.0));
        assert_eq!(pts[0], [1.0, 0.0, 0.0]);
        assert!(placed(Place::Hall, &[[1.0, 0.0, 0.0]], None).is_none());
        let (from, pts) = placed(
            Place::Hall,
            &[[1.0, 0.0, 0.5]],
            Some((10.0, 5.0, std::f64::consts::FRAC_PI_2)),
        )
        .expect("hall");
        assert_eq!(from, (10.0, 5.0));
        assert!((pts[0][0] - 10.0).abs() < 1e-12 && (pts[0][1] - 6.0).abs() < 1e-12);
    }

    #[test]
    fn two_still_passes_make_the_wall_static_and_the_person_moved() {
        let mut live = Live::default();
        let t = Instant::now();
        live.start_pass(Place::Lab, t);
        let mut with_person = wall();
        with_person.push([1.05, 1.55, 1.0]);
        for _ in 0..10 {
            live.add(&with_person, None);
        }
        live.end_pass();
        live.start_pass(Place::Lab, t);
        for _ in 0..10 {
            live.add(&wall(), None);
        }
        live.end_pass();
        let v = live.view();
        assert_eq!(v.passes_done, 2);
        assert_eq!(v.recording, None);
        assert_eq!(v.moved_groups, 1);
        assert!(v.static_share > 0.9);
        assert!(v.cells.iter().any(|c| c[2] == 2.0));
        assert!(v.gap_count > 0);
    }

    #[test]
    fn a_silent_pass_is_not_kept_and_a_new_place_starts_over() {
        let mut live = Live::default();
        let t = Instant::now();
        live.start_pass(Place::Hall, t);
        live.end_pass();
        assert_eq!(live.view().passes_done, 0);
        live.start_pass(Place::Hall, t);
        live.add(&wall(), Some((0.0, 0.0, 0.0)));
        live.end_pass();
        assert_eq!(live.view().passes_done, 1);
        live.start_pass(Place::Campus, t);
        assert_eq!(live.view().passes_done, 0);
        assert_eq!(live.view().recording, Some(1));
    }
}
