//! The lane finder as a pose sensor: where the car is across its lane, as a map pose.
//!
//! No ROS here: the Rust twin of `aav_lane_pose_py`'s `lane_fix.py`. The node,
//! `lane-pose-node`, feeds it.
//!
//! The camera sees the painted lines; the lane map knows where they are. Together they say
//! where the car is **across** the road, to a few centimetres, but nothing about where it
//! is **along** it. So the pose this makes is sure across the lane and unsure along it:
//!
//! ```text
//!          along the lane: sigma_along (50 m: no information)
//!         <───────────────────────────────────────────────>
//!    ════════════════════════════════════════════════════════  edge line
//!                               ▲ d (+ = left of the centre)
//!    ─ ─ ─ ─ ─ ─ ─ ─ ─ ─ ─ ─ ─ ─●─ the car ─ ─ ─ ─ ─ ─ ─ ─ ─   the lane's centre (map)
//!                               ▼ sigma_across (0.15 m, both lines)
//!    ════════════════════════════════════════════════════════  edge line
//! ```
//!
//! | Step | What |
//! |---|---|
//! | [`seen_from`] | the lines (base_link) → `d`, the car from the lane's centre; `psi`, its angle |
//! | [`LanePose::update`] | the gates ([`Refusal`]); then the map lane's centre moved `d` sideways |
//!
//! Signs as REP-103: x forward, y left, `d` + when the car is left of the centre, `psi` +
//! when the car points left of the lane. Units: m, rad, s. The map frame.
//!
//! The same answers as the Python: `tests/vectors.rs` reads `vectors.json`, written by
//! `gen_vectors.py` from `lane_fix.py`.

#![warn(missing_docs, clippy::missing_errors_doc, clippy::must_use_candidate)]

use std::collections::BTreeMap;
use std::fmt;

use behaviour_core::lanes::{Lane, LaneMap};
use behaviour_core::{hypot, py_max, py_min};

pub use behaviour_core::lanes::{self, LanesError};

/// m², rad²: what the pose says nothing about (z, roll, pitch).
pub const LOOSE: f64 = 1.0e3;

/// The gates and the covariance. The node makes each one a parameter of the same name.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Settings {
    /// 0-1: the surest line must reach it.
    pub min_confidence: f64,
    /// rad: the car against the lane.
    pub max_heading: f64,
    /// rad: psi against the filter's yaw less the lane's.
    pub max_heading_gap: f64,
    /// 1/m: the lines' curvature against the map lane's.
    pub max_bend_gap: f64,
    /// m: both lines' gap against the map lane's width.
    pub width_tolerance: f64,
    /// m: d against the last one taken ...
    pub max_jump: f64,
    /// s: ... under this long ago.
    pub jump_window: f64,
    /// m: d against where the filter puts the car.
    pub max_innovation: f64,
    /// m: no junction or road end this far behind ...
    pub behind: f64,
    /// m: ... and this far ahead (the camera sees 4-16 m).
    pub ahead: f64,
    /// m: the walk along the lane, for those checks.
    pub step: f64,
    /// m: across the lane, both lines seen.
    pub sigma_both: f64,
    /// m: across the lane, one line seen.
    pub sigma_one: f64,
    /// m: along the lane (no information).
    pub sigma_along: f64,
    /// rad: the lane's heading less psi (both lines; twice this with one).
    pub sigma_yaw: f64,
}

impl Default for Settings {
    fn default() -> Self {
        Settings {
            min_confidence: 0.5,
            max_heading: 0.3,
            max_heading_gap: 0.05,
            max_bend_gap: 0.003,
            width_tolerance: 0.6,
            max_jump: 0.4,
            jump_window: 1.0,
            max_innovation: 1.5,
            behind: 4.0,
            ahead: 12.0,
            step: 4.0,
            sigma_both: 0.15,
            sigma_one: 0.30,
            sigma_along: 50.0,
            sigma_yaw: 0.05,
        }
    }
}

/// Settings that can't be used.
#[derive(Debug, Clone, PartialEq)]
pub enum SettingsError {
    /// `step` is not above 0: the walk along the lane would never end.
    Step(f64),
}

impl fmt::Display for SettingsError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            SettingsError::Step(v) => write!(f, "step:={v}: must be above 0 m"),
        }
    }
}

impl std::error::Error for SettingsError {}

impl Settings {
    /// The settings, checked.
    ///
    /// # Errors
    ///
    /// [`SettingsError::Step`] if `step` is not above 0 (the Python would loop for ever).
    pub fn checked(self) -> Result<Self, SettingsError> {
        if self.step > 0.0 {
            Ok(self)
        } else {
            Err(SettingsError::Step(self.step))
        }
    }
}

/// One painted line in base_link: y = a x² + b x + c (m).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Line {
    /// 1/m.
    pub a: f64,
    /// The slope.
    pub b: f64,
    /// m: where it crosses x = 0.
    pub c: f64,
}

/// How many lines the camera saw.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Lines {
    /// One: the other side from the lane's width.
    One,
    /// Both.
    Both,
}

/// What the camera says: the car against the lane's centre, at base_link.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Seen {
    /// m, d: + = the car is left of the lane's centre.
    pub offset: f64,
    /// rad, psi: + = the car points left of the lane.
    pub heading: f64,
    /// m: between the lines (the finder's guess with one line).
    pub width: f64,
    /// One line or both.
    pub lines: Lines,
    /// 0-1: the surest line's.
    pub confidence: f64,
    /// 1/m: the centre line's bend at the car, + = bends left.
    pub curvature: f64,
}

/// A pose for the EKF: map frame, sure across the lane only.
#[derive(Debug, Clone, PartialEq)]
pub struct Fix {
    /// m.
    pub x: f64,
    /// m.
    pub y: f64,
    /// rad.
    pub yaw: f64,
    /// 36 numbers, row-major: x, y, z, roll, pitch, yaw.
    pub covariance: [f64; 36],
    /// m: d, as measured.
    pub offset: f64,
    /// The road's name.
    pub road: String,
}

/// Why a picture gave no fix: the gates, in the order they are tried.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Refusal {
    /// No line detected.
    NoLine,
    /// The surest line under `min_confidence`.
    Confidence,
    /// The car more than `max_heading` from the lane (changing lanes, a junction).
    Turned,
    /// The filter's pose is on no road of the map.
    OffRoad,
    /// Another road, or the road's end, from `behind` m behind to `ahead` m ahead.
    Junction,
    /// `psi` off the filter's own angle to the lane by over `max_heading_gap`.
    Heading,
    /// The lines' bend off the map lane's by over `max_bend_gap`.
    Bend,
    /// Both lines seen, their gap off the map lane's width by over `width_tolerance`.
    Width,
    /// `d` moved more than `max_jump` from the last one taken, under `jump_window` s ago.
    Jump,
    /// `d` over `max_innovation` from where the filter has the car (the other lane?).
    Innovation,
}

impl Refusal {
    /// The Python's word for it (the counts in the log).
    #[must_use]
    pub fn as_str(self) -> &'static str {
        match self {
            Refusal::NoLine => "no line",
            Refusal::Confidence => "confidence",
            Refusal::Turned => "turned",
            Refusal::OffRoad => "off road",
            Refusal::Junction => "junction",
            Refusal::Heading => "heading",
            Refusal::Bend => "bend",
            Refusal::Width => "width",
            Refusal::Jump => "jump",
            Refusal::Innovation => "innovation",
        }
    }
}

impl fmt::Display for Refusal {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.as_str())
    }
}

/// The car against the lane's centre from the lines detected (`None`: no line).
///
/// The centre line at x = 0 (base_link, under the rear axle): the middle of both lines,
/// or half the width beside one. A straight centre line y = c + b x seen from a car `d`
/// left of it and turned `psi` has b = -tan(psi) and c = -d / cos(psi).
#[must_use]
pub fn seen_from(
    left: Option<&Line>,
    right: Option<&Line>,
    width: f64,
    left_confidence: f64,
    right_confidence: f64,
) -> Option<Seen> {
    if let (Some(l), Some(r)) = (left, right) {
        let (c, b) = ((l.c + r.c) / 2.0, (l.b + r.b) / 2.0);
        let psi = -b.atan();
        return Some(Seen {
            offset: -c * psi.cos(),
            heading: psi,
            width: (l.c - r.c) * psi.cos(),
            lines: Lines::Both,
            confidence: py_max(left_confidence, right_confidence),
            curvature: l.a + r.a,
        });
    }
    let (line, side, confidence) = match (left, right) {
        (Some(l), _) => (l, -1.0, left_confidence),
        (None, Some(r)) => (r, 1.0, right_confidence),
        (None, None) => return None,
    };
    let c = line.c + side * width / 2.0 * (1.0 + line.b * line.b).sqrt();
    let psi = -line.b.atan();
    Some(Seen {
        offset: -c * psi.cos(),
        heading: psi,
        width,
        lines: Lines::One,
        confidence,
        curvature: 2.0 * line.a,
    })
}

fn wrap(angle: f64) -> f64 {
    angle.sin().atan2(angle.cos())
}

/// The 6 × 6 covariance (row-major): x, y from the lane's axes; yaw; [`LOOSE`] the rest.
#[must_use]
pub fn across_covariance(heading: f64, across: f64, along: f64, yaw: f64) -> [f64; 36] {
    let (c, s) = (heading.cos(), heading.sin());
    let (va, vc) = (along * along, across * across);
    // R diag(along, across) Rᵀ, R the lane's heading.
    let xx = va * c * c + vc * s * s;
    let yy = va * s * s + vc * c * c;
    let xy = (va - vc) * c * s;
    let mut cov = [0.0; 36];
    cov[0] = xx;
    cov[1] = xy;
    cov[6] = xy;
    cov[7] = yy;
    cov[14] = LOOSE;
    cov[21] = LOOSE;
    cov[28] = LOOSE;
    cov[35] = yaw * yaw;
    cov
}

/// Where the filter has base_link, map frame.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Pose {
    /// m.
    pub x: f64,
    /// m.
    pub y: f64,
    /// rad.
    pub yaw: f64,
}

/// The gates, and the last offset taken (for the jump gate). One per lane finder.
#[derive(Debug, Clone)]
pub struct LanePose {
    lanes: LaneMap,
    settings: Settings,
    /// (t, d) of the last fix.
    last: Option<(f64, f64)>,
    /// Each picture's outcome since the last summary: `ok` or a [`Refusal`]'s word.
    counts: BTreeMap<&'static str, u64>,
}

impl LanePose {
    /// The gates on this lane map.
    #[must_use]
    pub fn new(lanes: LaneMap, settings: Settings) -> Self {
        LanePose {
            lanes,
            settings,
            last: None,
            counts: BTreeMap::new(),
        }
    }

    /// The lane map.
    #[must_use]
    pub fn lanes(&self) -> &LaneMap {
        &self.lanes
    }

    /// The fix for one picture at time `t` (s), or why there is none.
    ///
    /// `pose`: where the filter has base_link at `t`, map frame.
    ///
    /// # Errors
    ///
    /// The [`Refusal`] of the first gate the picture failed.
    pub fn update(&mut self, t: f64, pose: Pose, seen: Option<&Seen>) -> Result<Fix, Refusal> {
        let out = self.gate(t, pose, seen);
        let word = match &out {
            Ok(_) => "ok",
            Err(why) => why.as_str(),
        };
        *self.counts.entry(word).or_insert(0) += 1;
        out
    }

    fn gate(&mut self, t: f64, pose: Pose, seen: Option<&Seen>) -> Result<Fix, Refusal> {
        let s = self.settings;
        let seen = seen.ok_or(Refusal::NoLine)?;
        if seen.confidence < s.min_confidence {
            return Err(Refusal::Confidence);
        }
        if seen.heading.abs() > s.max_heading {
            return Err(Refusal::Turned);
        }
        let Pose { x, y, yaw } = pose;
        let lane = self.lanes.lane_at(x, y, yaw).ok_or(Refusal::OffRoad)?;
        let bend = self.bend(&lane).ok_or(Refusal::Junction)?;
        if (seen.heading - wrap(yaw - lane.heading)).abs() > s.max_heading_gap {
            return Err(Refusal::Heading);
        }
        if (seen.curvature - bend).abs() > s.max_bend_gap {
            return Err(Refusal::Bend);
        }
        if seen.lines == Lines::Both
            && (seen.width - (lane.left_soft + lane.right_soft)).abs() > s.width_tolerance
        {
            return Err(Refusal::Width);
        }
        if let Some((then, d)) = self.last {
            let since = t - then;
            if (0.0..s.jump_window).contains(&since) && (seen.offset - d).abs() > s.max_jump {
                return Err(Refusal::Jump);
            }
        }
        // Left of the lane.
        let (nx, ny) = (-lane.heading.sin(), lane.heading.cos());
        let estimate = (x - lane.x) * nx + (y - lane.y) * ny;
        if (seen.offset - estimate).abs() > s.max_innovation {
            return Err(Refusal::Innovation);
        }
        self.last = Some((t, seen.offset));
        let (across, sigma_yaw) = match seen.lines {
            Lines::Both => (s.sigma_both, s.sigma_yaw * 1.0),
            Lines::One => (s.sigma_one, s.sigma_yaw * 2.0),
        };
        Ok(Fix {
            x: lane.x + seen.offset * nx,
            y: lane.y + seen.offset * ny,
            yaw: wrap(lane.heading + seen.heading),
            covariance: across_covariance(lane.heading, across, s.sigma_along, sigma_yaw),
            offset: seen.offset,
            road: lane.road,
        })
    }

    /// Whether exactly this road, and no other's tarmac, is at the lane's point.
    fn only_road(&self, at: &Lane, road: &str) -> bool {
        matches!(self.lanes.road_names_at(at.x, at.y).as_slice(), [r] if r == road)
    }

    /// The lane's curvature ahead (1/m, + = left), or `None` near a junction.
    ///
    /// `None` unless one road, and no other's tarmac, runs from `behind` to `ahead` m. The
    /// curvature: the lane's turn over the first `ahead` / 2 m (the camera's near half).
    fn bend(&self, lane: &Lane) -> Option<f64> {
        let s = &self.settings;
        let mut bend = 0.0;
        for (sign, reach) in [(-1.0, s.behind), (1.0, s.ahead)] {
            let mut here = lane.clone();
            let mut gone = 0.0;
            loop {
                if !self.only_road(&here, &lane.road) {
                    return None;
                }
                if gone >= reach {
                    break;
                }
                if sign > 0.0 && gone >= s.ahead / 2.0 && bend == 0.0 {
                    bend = wrap(here.heading - lane.heading) / gone;
                }
                let step = py_min(s.step, reach - gone);
                gone += step;
                let next = self.lanes.lane_at(
                    here.x + sign * step * here.heading.cos(),
                    here.y + sign * step * here.heading.sin(),
                    here.heading,
                )?;
                // Past the road's end the lane's point stays at the end, so it moves too
                // little (on a bend the chord still moves nearly a whole step).
                if next.road != lane.road || hypot(next.x - here.x, next.y - here.y) < 0.8 * step {
                    return None;
                }
                here = next;
            }
        }
        Some(bend)
    }

    /// The counts by reason, as one line (`junction 14, ok 120`), and start counting again.
    pub fn summary(&mut self) -> String {
        let line = self
            .counts
            .iter()
            .map(|(k, v)| format!("{k} {v}"))
            .collect::<Vec<_>>()
            .join(", ");
        self.counts.clear();
        if line.is_empty() {
            "nothing".to_string()
        } else {
            line
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use behaviour_core::lanes::Road;
    use std::f64::consts::PI;

    fn road() -> Road {
        // The road world: one lane, 3.5 m between the lines, east along y = 0.
        Road {
            name: "road".into(),
            points: vec![(-20.0, 0.0), (100.0, 0.0)],
            width: 4.5,
            lanes: 1,
            oneway: false,
            edge_inset: 0.5,
        }
    }

    fn seen(d: f64) -> Seen {
        Seen {
            offset: d,
            heading: 0.0,
            width: 3.5,
            lines: Lines::Both,
            confidence: 0.9,
            curvature: 0.0,
        }
    }

    fn at(x: f64, y: f64, yaw: f64) -> Pose {
        Pose { x, y, yaw }
    }

    #[test]
    fn both_lines_give_the_offset_and_heading() {
        let psi: f64 = 0.1;
        let b = -psi.tan();
        let left = Line {
            a: 0.0,
            b,
            c: (1.75 - 0.3) / psi.cos(),
        };
        let right = Line {
            a: 0.0,
            b,
            c: (-1.75 - 0.3) / psi.cos(),
        };
        let s = seen_from(Some(&left), Some(&right), 3.5, 0.9, 0.8).expect("seen");
        assert!((s.offset - 0.3).abs() < 1e-12 && (s.heading - psi).abs() < 1e-12);
        assert!((s.width - 3.5).abs() < 1e-12 && s.lines == Lines::Both);
        let one = seen_from(None, Some(&right), 3.5, 0.0, 0.7).expect("one");
        assert!((one.offset - 0.3).abs() < 1e-12 && one.lines == Lines::One);
        assert!(seen_from(None, None, 3.5, 0.0, 0.0).is_none());
    }

    #[test]
    fn a_straight_lane_moves_the_pose_across_only() {
        let mut lp = LanePose::new(LaneMap::new(vec![road()]), Settings::default());
        let fix = lp
            .update(0.0, at(30.0, 0.5, 0.0), Some(&seen(0.2)))
            .expect("ok");
        assert!((fix.x - 30.0).abs() < 1e-12 && (fix.y - 0.2).abs() < 1e-12);
        assert_eq!(fix.road, "road");
        let west = lp
            .update(5.0, at(30.0, -0.1, PI), Some(&seen(0.2)))
            .expect("ok");
        assert!((west.y + 0.2).abs() < 1e-12);
    }

    #[test]
    fn the_gates_refuse_and_are_counted() {
        let mut lp = LanePose::new(LaneMap::new(vec![road()]), Settings::default());
        assert_eq!(
            lp.update(0.0, at(30.0, 0.0, 0.0), None),
            Err(Refusal::NoLine)
        );
        assert_eq!(
            lp.update(0.0, at(30.0, 8.0, 0.0), Some(&seen(0.1))),
            Err(Refusal::OffRoad)
        );
        assert_eq!(
            lp.update(0.0, at(95.0, 0.0, 0.0), Some(&seen(0.1))),
            Err(Refusal::Junction)
        );
        assert_eq!(
            lp.update(0.0, at(30.0, 0.0, 0.0), Some(&seen(-1.9))),
            Err(Refusal::Innovation)
        );
        assert!(lp.update(0.0, at(30.0, 0.0, 0.0), Some(&seen(0.1))).is_ok());
        assert_eq!(
            lp.update(0.2, at(30.5, 0.0, 0.0), Some(&seen(0.7))),
            Err(Refusal::Jump)
        );
        assert_eq!(
            lp.summary(),
            "innovation 1, jump 1, junction 1, no line 1, off road 1, ok 1"
        );
        assert_eq!(lp.summary(), "nothing");
    }

    #[test]
    fn the_covariance_is_sure_across_the_lane_only() {
        let heading: f64 = 0.7;
        let cov = across_covariance(heading, 0.1, 50.0, 0.05);
        let var =
            |u: (f64, f64)| cov[0] * u.0 * u.0 + 2.0 * cov[1] * u.0 * u.1 + cov[7] * u.1 * u.1;
        assert!((var((-heading.sin(), heading.cos())) - 0.01).abs() < 1e-9);
        assert!((var((heading.cos(), heading.sin())) - 2500.0).abs() < 1e-6);
        assert_eq!(cov[1], cov[6]);
    }

    #[test]
    fn a_step_of_zero_is_refused() {
        let bad = Settings {
            step: 0.0,
            ..Settings::default()
        };
        assert_eq!(bad.checked(), Err(SettingsError::Step(0.0)));
        assert!(Settings::default().checked().is_ok());
    }
}
