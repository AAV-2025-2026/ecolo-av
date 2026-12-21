//! ② Watch (Places as the home, step 4): what moves against the map, and how the car
//! moves, each place in its own layout (PH1, Ben 18 Dec: Lab A, Hall C, Test track C with
//! the model's line, Campus B with a controls strip). No ROS here: `web_lab` pushes each
//! sample in ([`Watch::push`]) and the level body's status ([`Watch::body`]).
//!
//! | Line | From |
//! |---|---|
//! | `speed_asked`, `speed` | `/control/cmd_vel`'s x; the local EKF's forward speed |
//! | `steer_asked`, `steer` | `/ego/actuator_cmd`'s angle; `/vehicle/steering`'s measured |
//! | `accel_asked`, `accel` | `/ego/actuator_cmd`'s acceleration; the speed's change (braking below 0) |
//! | `yaw_rate` | the local EKF's turn rate |
//! | `pitch`, `roll`, `pred_pitch`, `pred_roll` | the level body's status: the body's sway and the springs' prediction (the model's line) |
//!
//! The Body panel reads the rest of the level body's status: its state, the self-check,
//! the 10 Hz line, the IMU's spreads and the Allan numbers (`docs/interfaces.yaml`,
//! `/localization/level_body/status`).

use std::{
    collections::{BTreeMap, VecDeque},
    time::{Duration, Instant},
};

use serde::Serialize;

use crate::record::Place;

/// s: the graphs' window.
pub const SPAN: f64 = 30.0;
/// s: one point per line at most this often (the page's graphs).
pub const STEP: f64 = 0.1;
/// s: the speed's change for the acceleration is taken over this.
pub const ACCEL_OVER: f64 = 0.3;
/// The level body's status older than this: not shown.
pub const BODY_FRESH: Duration = Duration::from_secs(2);

/// The lines a sample may go on.
pub const LINES: [&str; 11] = [
    "speed_asked",
    "speed",
    "steer_asked",
    "steer",
    "accel_asked",
    "accel",
    "yaw_rate",
    "pitch",
    "roll",
    "pred_pitch",
    "pred_roll",
];

/// Each place's layout (PH1).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Default)]
pub enum Layout {
    #[default]
    /// Four panels: top down, the camera's names, the IMU's noise, the body.
    A,
    /// Big top down, a strip of graphs (and the controls strip, on the campus).
    B,
    /// Graphs first, the car's motion large.
    C,
}

/// The layout a place shows, and whether the model's line is drawn over the graphs.
#[must_use]
pub fn layout_of(place: Place) -> (Layout, bool) {
    match place {
        Place::Lab => (Layout::A, false),
        Place::Hall => (Layout::C, false),
        Place::TestTrack => (Layout::C, true),
        Place::Campus => (Layout::B, false),
    }
}

/// The level body's status: level, message and its `key: value` pairs.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct BodyStatus {
    /// diagnostic_msgs: 0 OK, 1 WARN, 2 ERROR, 3 STALE.
    pub level: u8,
    pub message: String,
    pub values: Vec<(String, String)>,
}

impl BodyStatus {
    fn get(&self, key: &str) -> Option<&str> {
        self.values
            .iter()
            .find(|(k, _)| k == key)
            .map(|(_, v)| v.as_str())
    }

    pub(crate) fn number(&self, key: &str) -> Option<f64> {
        self.get(key)?
            .trim()
            .parse()
            .ok()
            .filter(|v: &f64| v.is_finite())
    }

    fn numbers(&self, key: &str) -> Vec<f64> {
        self.get(key)
            .map(|v| {
                v.split_whitespace()
                    .filter_map(|n| n.parse().ok())
                    .collect()
            })
            .unwrap_or_default()
    }
}

/// What the Body panel shows.
#[derive(Debug, Clone, Serialize, PartialEq, Default)]
pub struct BodyView {
    pub level: u8,
    pub message: String,
    /// WAITING, LEVEL, STALE.
    pub state: String,
    /// rad.
    pub roll: Option<f64>,
    pub pitch: Option<f64>,
    pub pred_roll: Option<f64>,
    pub pred_pitch: Option<f64>,
    pub slope_roll: Option<f64>,
    pub slope_pitch: Option<f64>,
    /// The self-check's words, and the 10 Hz line's size (m/s²).
    pub selfcheck: Option<String>,
    pub line_10hz: Option<f64>,
    /// The IMU's spreads, `spread_gx`.. `spread_az`, as measured standing.
    pub spreads: Vec<(String, f64)>,
    /// The Allan numbers: tau, and each axis's.
    pub allan: Vec<(String, f64)>,
    /// The last hard stop against the model: its times, the measured pitch, the springs'.
    pub step_t: Vec<f64>,
    pub step_pitch: Vec<f64>,
    pub step_pred: Vec<f64>,
}

impl BodyView {
    #[must_use]
    pub fn of(s: &BodyStatus) -> Self {
        let pick = |prefix: &str| -> Vec<(String, f64)> {
            s.values
                .iter()
                .filter(|(k, _)| k.starts_with(prefix))
                .filter_map(|(k, v)| v.trim().parse().ok().map(|n| (k.clone(), n)))
                .collect()
        };
        Self {
            level: s.level,
            message: s.message.clone(),
            state: s.get("state").unwrap_or("").to_owned(),
            roll: s.number("roll"),
            pitch: s.number("pitch"),
            pred_roll: s.number("pred_roll"),
            pred_pitch: s.number("pred_pitch"),
            slope_roll: s.number("slope_roll"),
            slope_pitch: s.number("slope_pitch"),
            selfcheck: s.get("selfcheck").map(str::to_owned),
            line_10hz: s.number("line_10hz"),
            spreads: pick("spread_"),
            allan: pick("allan_"),
            step_t: s.numbers("step_t"),
            step_pitch: s.numbers("step_pitch"),
            step_pred: s.numbers("step_pred"),
        }
    }
}

/// What the page draws: each line's points (seconds before now, value), the body.
#[derive(Debug, Clone, Serialize, PartialEq, Default)]
pub struct WatchView {
    /// Each place's layout and whether the model's line is drawn (the page follows it).
    pub layouts: BTreeMap<&'static str, (Layout, bool)>,
    pub lines: BTreeMap<&'static str, Vec<[f64; 2]>>,
    pub body: Option<BodyView>,
}

/// Named lines of samples: at most one point every `step` s, the last `span` s kept.
/// Watch's and the Monitor's ([`crate::monitor`]) graphs both keep theirs in one.
#[derive(Debug)]
pub struct Lines {
    span: f64,
    step: f64,
    lines: BTreeMap<&'static str, VecDeque<(Instant, f64)>>,
}

impl Lines {
    #[must_use]
    pub fn new(span: f64, step: f64) -> Self {
        Self {
            span,
            step,
            lines: BTreeMap::new(),
        }
    }

    /// One sample on `name`; a NaN is dropped, and so is one sooner than `step` after the
    /// last. Whether it was kept.
    pub fn push(&mut self, name: &'static str, value: f64, at: Instant) -> bool {
        if !value.is_finite() {
            return false;
        }
        let line = self.lines.entry(name).or_default();
        if line
            .back()
            .is_some_and(|(t, _)| at.saturating_duration_since(*t).as_secs_f64() < self.step)
        {
            return false;
        }
        line.push_back((at, value));
        while line
            .front()
            .is_some_and(|(t, _)| at.saturating_duration_since(*t).as_secs_f64() > self.span)
        {
            line.pop_front();
        }
        true
    }

    /// Every line, by name.
    pub fn iter(&self) -> impl Iterator<Item = (&'static str, &VecDeque<(Instant, f64)>)> {
        self.lines.iter().map(|(n, l)| (*n, l))
    }

    /// One line's samples, oldest first.
    pub fn line(&self, name: &str) -> Option<&VecDeque<(Instant, f64)>> {
        self.lines.get(name)
    }
}

impl Default for Lines {
    fn default() -> Self {
        Self::new(SPAN, STEP)
    }
}

/// The samples of the last [`SPAN`] s.
#[derive(Debug, Default)]
pub struct Watch {
    lines: Lines,
    body: Option<(BodyStatus, Instant)>,
    speeds: VecDeque<(Instant, f64)>,
}

impl Watch {
    /// One sample on a line; an unknown name or a NaN is dropped. At most one point every
    /// [`STEP`] s.
    pub fn push(&mut self, name: &str, value: f64, at: Instant) {
        let Some(name) = LINES.iter().copied().find(|n| *n == name) else {
            return;
        };
        if !value.is_finite() {
            return;
        }
        if name == "speed" {
            self.accel_from(value, at);
        }
        self.lines.push(name, value, at);
    }

    /// The acceleration from the speed's change over [`ACCEL_OVER`].
    fn accel_from(&mut self, speed: f64, at: Instant) {
        self.speeds.push_back((at, speed));
        while self.speeds.len() > 2
            && self
                .speeds
                .get(1)
                .is_some_and(|(t, _)| at.saturating_duration_since(*t).as_secs_f64() >= ACCEL_OVER)
        {
            self.speeds.pop_front();
        }
        if let Some(&(t0, v0)) = self.speeds.front() {
            let dt = at.saturating_duration_since(t0).as_secs_f64();
            if dt >= ACCEL_OVER {
                self.push("accel", (speed - v0) / dt, at);
            }
        }
    }

    /// The level body's status: its sway onto the lines, the rest for the panel.
    pub fn body(&mut self, status: BodyStatus, at: Instant) {
        for key in ["pitch", "roll", "pred_pitch", "pred_roll"] {
            if let Some(v) = status.number(key) {
                self.push(key, v, at);
            }
        }
        self.body = Some((status, at));
    }

    #[must_use]
    pub fn view(&self, now: Instant) -> WatchView {
        WatchView {
            layouts: Place::ALL
                .into_iter()
                .map(|p| (p.name(), layout_of(p)))
                .collect(),
            lines: self
                .lines
                .iter()
                .map(|(name, pts)| {
                    (
                        name,
                        pts.iter()
                            .map(|(t, v)| [-now.saturating_duration_since(*t).as_secs_f64(), *v])
                            .filter(|p| p[0] >= -SPAN)
                            .collect(),
                    )
                })
                .collect(),
            body: self
                .body
                .as_ref()
                .filter(|(_, at)| now.saturating_duration_since(*at) <= BODY_FRESH)
                .map(|(s, _)| BodyView::of(s)),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn status(pairs: &[(&str, &str)]) -> BodyStatus {
        BodyStatus {
            level: 0,
            message: "LEVEL".into(),
            values: pairs
                .iter()
                .map(|(k, v)| ((*k).to_owned(), (*v).to_owned()))
                .collect(),
        }
    }

    #[test]
    fn each_place_has_bens_layout() {
        assert_eq!(layout_of(Place::Lab), (Layout::A, false));
        assert_eq!(layout_of(Place::Hall), (Layout::C, false));
        assert_eq!(layout_of(Place::TestTrack), (Layout::C, true));
        assert_eq!(layout_of(Place::Campus), (Layout::B, false));
    }

    #[test]
    fn the_lines_keep_30_s_at_10_hz() {
        let mut w = Watch::default();
        let t0 = Instant::now();
        for k in 0..1000 {
            w.push("speed_asked", 1.0, t0 + Duration::from_millis(50 * k));
        }
        let now = t0 + Duration::from_millis(50 * 999);
        let v = w.view(now);
        let pts = &v.lines["speed_asked"];
        // 30 s at one point a tenth: about 300.
        assert!((295..=302).contains(&pts.len()), "{}", pts.len());
        let (lo, hi) = pts.iter().fold((0.0f64, -1e9f64), |(lo, hi), p| {
            (lo.min(p[0]), hi.max(p[0]))
        });
        assert!(hi <= 0.0 && lo >= -SPAN - 1e-6, "{lo} {hi}");
        w.push("nonsense", 1.0, now);
        w.push("speed", f64::NAN, now);
        assert!(!w.view(now).lines.contains_key("nonsense"));
    }

    #[test]
    fn braking_shows_as_a_falling_speed() {
        let mut w = Watch::default();
        let t0 = Instant::now();
        // 2 m/s down at 1.5 m/s².
        for k in 0..20 {
            let t = f64::from(k) * 0.05;
            w.push("speed", 2.0 - 1.5 * t, t0 + Duration::from_secs_f64(t));
        }
        let v = w.view(t0 + Duration::from_secs(1));
        let a = v.lines["accel"].last().expect("accel")[1];
        assert!((a + 1.5).abs() < 1e-6, "{a}");
    }

    #[test]
    fn the_body_panel_reads_the_level_bodys_status() {
        let mut w = Watch::default();
        let t0 = Instant::now();
        w.body(
            status(&[
                ("state", "LEVEL"),
                ("pitch", "0.021"),
                ("pred_pitch", "0.019"),
                ("roll", "-0.004"),
                ("yaw_rate", "0.1"),
                ("selfcheck", "OK"),
                ("line_10hz", "0.02"),
                ("spread_gx", "0.001"),
                ("allan_gx", "0.0003"),
                ("step_t", "0 0.1 0.2"),
                ("step_pitch", "0 0.01 0.02"),
            ]),
            t0,
        );
        let v = w.view(t0);
        let b = v.body.expect("body");
        assert_eq!(b.state, "LEVEL");
        assert_eq!(b.pitch, Some(0.021));
        assert_eq!(b.spreads, vec![("spread_gx".to_owned(), 0.001)]);
        assert_eq!(b.allan, vec![("allan_gx".to_owned(), 0.0003)]);
        assert_eq!(b.step_t.len(), 3);
        assert!(v.lines.contains_key("pred_pitch") && v.lines.contains_key("pitch"));
        // Stale: no panel.
        assert!(w.view(t0 + Duration::from_secs(5)).body.is_none());
    }
}
