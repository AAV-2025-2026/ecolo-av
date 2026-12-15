//! The Parts tab (the digital twin, step 3: docs/designs/2026-12-03_digital-twin.md,
//! section 5): each slot of this car and the part in it, from `/system/parts`; on a
//! virtual car, with `--parts`, a button per allowed part that asks the parts keeper to
//! swap (`/system/swap_part`). No ROS here: the feed hands in what ROS said.
//!
//! | Rule | Here |
//! |---|---|
//! | Read only unless the launch switch turns the buttons on (`--parts`; `web.launch.py parts:=true`, `sim.launch.py web_parts:=`, on with `keeper:=true`) | [`PartsTab::buttons`] |
//! | Buttons only on a virtual car: `/system/car` says VIRTUAL_CAR; with no `/system/car`, every source SIM | [`PartsTab::buttons`] |
//! | The real car: the parts shown, never a button; a swap asked anyway is refused here, and its keeper wouldn't run | [`PartsTab::check`] |
//! | Only a part the slot allows, and only a slot the keeper holds (`allowed` not empty) | [`PartsTab::check`] |
//! | The keeper's answer (accepted, or refused with why) shown until the next one | [`PartsTab::answered`] |

use panel_core::rules::Kind;
use serde::Serialize;

/// `CarInfo.kind`'s values.
pub const REAL_CAR: u8 = 0;
pub const VIRTUAL_CAR: u8 = 1;

/// One slot, as `/system/parts` says it (`PartSlot.msg`).
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct SlotRow {
    pub slot: String,
    pub part: String,
    /// REAL, SIM, BENCH, REPLAY, STANDS: where its data comes from.
    pub source: String,
    /// LIVE, SWAPPING or FAILED.
    pub state: String,
    pub why: String,
    pub swapped_by: String,
    /// When the last swap was asked: s since 1970; 0 when the car started with it.
    pub swapped_at: f64,
    /// The parts a swap may pick here (empty: none while the car runs).
    pub allowed: Vec<String>,
}

/// A `SensorSource` value in words.
pub fn source_word(source: u8) -> &'static str {
    match source {
        0 => "REAL",
        1 => "SIM",
        2 => "BENCH",
        3 => "REPLAY",
        4 => "STANDS",
        _ => "UNKNOWN",
    }
}

/// A `PartSlot.state` in words.
pub fn state_word(state: u8) -> &'static str {
    match state {
        0 => "LIVE",
        1 => "SWAPPING",
        2 => "FAILED",
        _ => "UNKNOWN",
    }
}

/// What ROS said about this car's parts.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct PartsNews {
    /// `/system/car`: the car's name and kind, once heard.
    pub car: Option<(String, u8)>,
    /// `/system/parts`, once heard.
    pub slots: Option<Vec<SlotRow>>,
    /// `/system/algorithms`, once heard: (job, what does it), as the launch chose them.
    pub algorithms: Vec<(String, String)>,
    /// The keeper's last answer: (slot, part, accepted, why).
    pub answer: Option<(String, String, bool, String)>,
    /// `/system/virtual_things`'s line ("VIRTUAL: off", "VIRTUAL: 1 person"), once heard.
    pub virtual_line: Option<String>,
    /// The switch's last answer (`/world/virtual/switch`), in words.
    pub virtual_answer: Option<String>,
}

/// The slot name the Lot's "Virtual people" button sends (`slot=virtual&part=on|off`): not
/// a part, the virtual things' switch (`/world/virtual/switch`). The node itself refuses
/// "on" while the car moves; "off" works any time.
pub const VIRTUAL_SLOT: &str = "virtual";

/// "on" or "off" as the switch's value; None for any other word.
pub fn virtual_switch(part: &str) -> Option<bool> {
    match part {
        "on" => Some(true),
        "off" => Some(false),
        _ => None,
    }
}

/// The Parts tab.
#[derive(Debug, Clone)]
pub struct PartsTab {
    /// `--parts`.
    enabled: bool,
}

/// What the page shows of the Parts tab.
#[derive(Debug, Clone, Serialize, PartialEq)]
pub struct PartsView {
    /// The car's name, if `/system/car` was heard.
    pub car: String,
    /// "virtual car", "real car" or "".
    pub kind: String,
    /// Each slot, in the car file's order; empty until `/system/parts` is heard.
    pub slots: Vec<SlotRow>,
    /// What this car runs, job by job (`/system/algorithms`); empty until heard.
    pub algorithms: Vec<(String, String)>,
    /// Whether `/system/parts` was heard.
    pub heard: bool,
    /// The swap buttons show.
    pub buttons: bool,
    /// Why there are none, or what they do.
    pub why: String,
    /// The keeper's last answer, in words.
    pub answer: String,
    pub answer_ok: bool,
    /// `/system/virtual_things`'s line; empty until heard (the VIRTUAL bar on every tab).
    pub virtual_things: String,
    /// The switch's last answer.
    pub virtual_answer: String,
}

impl PartsTab {
    pub fn new(enabled: bool) -> Self {
        Self { enabled }
    }

    /// Whether this is a virtual car: `/system/car` says so, or (none heard) every source
    /// says SIM.
    fn virtual_car(news: &PartsNews, source: Kind) -> bool {
        match &news.car {
            Some((_, kind)) => *kind == VIRTUAL_CAR,
            None => source == Kind::Sim,
        }
    }

    /// Whether the swap buttons show, and why (not).
    pub fn buttons(&self, news: &PartsNews, source: Kind) -> (bool, String) {
        if matches!(&news.car, Some((_, kind)) if *kind == REAL_CAR) {
            return (
                false,
                "The real car: its parts change only when it restarts with another car file."
                    .into(),
            );
        }
        if !self.enabled {
            return (
                false,
                "Read only: aav_web --parts (web_parts:=true, or keeper:=true) adds the swap \
                 buttons on a virtual car."
                    .into(),
            );
        }
        if !Self::virtual_car(news, source) {
            return (
                false,
                "Not a virtual car (no /system/car, and the sources aren't SIM): no swaps.".into(),
            );
        }
        (
            true,
            "A swap stops the old part, then starts the new one: the sensor watchdog holds \
             the car while a sensor is silent, and lets go by itself."
                .into(),
        )
    }

    /// A swap the page asks for: why it may not be sent, or None.
    pub fn check(&self, news: &PartsNews, source: Kind, slot: &str, part: &str) -> Option<String> {
        let (on, why) = self.buttons(news, source);
        if !on {
            return Some(why);
        }
        let row = news
            .slots
            .as_ref()
            .and_then(|rows| rows.iter().find(|r| r.slot == slot));
        match row {
            None => Some(format!("no slot '{slot}' on /system/parts")),
            Some(r) if r.allowed.is_empty() => {
                Some(format!("{slot} is not swapped while the car runs"))
            }
            Some(r) if !r.allowed.iter().any(|p| p == part) => Some(format!(
                "{slot}: '{part}' is not one of {}",
                r.allowed.join(", ")
            )),
            Some(_) => None,
        }
    }

    /// What the page shows.
    pub fn view(&self, news: &PartsNews, source: Kind) -> PartsView {
        let (buttons, why) = self.buttons(news, source);
        let (answer, answer_ok) = match &news.answer {
            Some((slot, part, true, _)) => (format!("{slot} -> {part}: swapping"), true),
            Some((slot, part, false, why)) => (format!("{slot} -> {part}: refused: {why}"), false),
            None => (String::new(), true),
        };
        PartsView {
            car: news
                .car
                .as_ref()
                .map(|(n, _)| n.clone())
                .unwrap_or_default(),
            kind: match &news.car {
                Some((_, REAL_CAR)) => "real car".into(),
                Some((_, VIRTUAL_CAR)) => "virtual car".into(),
                _ => String::new(),
            },
            algorithms: news.algorithms.clone(),
            heard: news.slots.is_some(),
            slots: news.slots.clone().unwrap_or_default(),
            buttons,
            why,
            answer,
            answer_ok,
            virtual_things: news.virtual_line.clone().unwrap_or_default(),
            virtual_answer: news.virtual_answer.clone().unwrap_or_default(),
        }
    }
}

/// `slot=gps&part=world` from a query.
pub fn parse_query(query: Option<&str>) -> Option<(String, String)> {
    let mut slot = None;
    let mut part = None;
    for pair in query.into_iter().flat_map(|q| q.split('&')) {
        if let Some(v) = pair.strip_prefix("slot=") {
            slot = Some(v.to_owned());
        } else if let Some(v) = pair.strip_prefix("part=") {
            part = Some(v.to_owned());
        }
    }
    let ok = |s: &String| {
        !s.is_empty()
            && s.chars()
                .all(|c| c.is_ascii_alphanumeric() || c == '_' || c == '-')
    };
    Some((slot.filter(ok)?, part.filter(ok)?))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn row(slot: &str, allowed: &[&str]) -> SlotRow {
        SlotRow {
            slot: slot.into(),
            part: "real".into(),
            source: "SIM".into(),
            state: "LIVE".into(),
            why: String::new(),
            swapped_by: String::new(),
            swapped_at: 0.0,
            allowed: allowed.iter().map(|s| (*s).to_owned()).collect(),
        }
    }

    fn news(car: Option<u8>) -> PartsNews {
        PartsNews {
            car: car.map(|k| ("twin-1".to_owned(), k)),
            slots: Some(vec![
                row("gps", &["real", "world", "off"]),
                row("localization", &[]),
            ]),
            algorithms: vec![("planner".into(), "ours".into())],
            answer: None,
            virtual_line: None,
            virtual_answer: None,
        }
    }

    #[test]
    fn the_virtual_switch_takes_only_on_or_off() {
        assert_eq!(virtual_switch("on"), Some(true));
        assert_eq!(virtual_switch("off"), Some(false));
        assert_eq!(virtual_switch("maybe"), None);
        let mut n = news(Some(VIRTUAL_CAR));
        n.virtual_line = Some("VIRTUAL: 1 person".into());
        assert_eq!(
            PartsTab::new(true).view(&n, Kind::Sim).virtual_things,
            "VIRTUAL: 1 person"
        );
    }

    #[test]
    fn parts_no_buttons_without_the_switch() {
        let tab = PartsTab::new(false);
        let (on, why) = tab.buttons(&news(Some(VIRTUAL_CAR)), Kind::Sim);
        assert!(!on);
        assert!(why.contains("--parts"));
        assert!(tab
            .check(&news(Some(VIRTUAL_CAR)), Kind::Sim, "gps", "world")
            .is_some());
        // Read only still shows every slot.
        let view = tab.view(&news(Some(VIRTUAL_CAR)), Kind::Sim);
        assert_eq!(view.slots.len(), 2);
        assert_eq!(view.algorithms, [("planner".into(), "ours".into())]);
        assert!(view.heard && !view.buttons);
    }

    #[test]
    fn parts_no_buttons_on_the_real_car() {
        let tab = PartsTab::new(true);
        for source in [Kind::Real, Kind::Sim, Kind::Unknown] {
            let (on, why) = tab.buttons(&news(Some(REAL_CAR)), source);
            assert!(!on);
            assert!(why.contains("real car"));
            assert!(tab
                .check(&news(Some(REAL_CAR)), source, "gps", "world")
                .is_some());
        }
        // No /system/car: only every source SIM counts as virtual.
        assert!(!tab.buttons(&news(None), Kind::Real).0);
        assert!(!tab.buttons(&news(None), Kind::Unknown).0);
        assert!(tab.buttons(&news(None), Kind::Sim).0);
        assert_eq!(tab.view(&news(Some(REAL_CAR)), Kind::Real).kind, "real car");
    }

    #[test]
    fn parts_buttons_on_a_virtual_car_only_for_an_allowed_part() {
        let tab = PartsTab::new(true);
        let n = news(Some(VIRTUAL_CAR));
        assert!(tab.buttons(&n, Kind::Sim).0);
        assert_eq!(tab.check(&n, Kind::Sim, "gps", "world"), None);
        assert!(tab.check(&n, Kind::Sim, "gps", "moon").is_some());
        assert!(tab
            .check(&n, Kind::Sim, "localization", "gps_ekf")
            .is_some());
        assert!(tab.check(&n, Kind::Sim, "wheels", "x").is_some());
    }

    #[test]
    fn parts_the_keepers_answer_shows() {
        let tab = PartsTab::new(true);
        let mut n = news(Some(VIRTUAL_CAR));
        n.answer = Some((
            "gps".into(),
            "world".into(),
            false,
            "gps is swapping already".into(),
        ));
        let v = tab.view(&n, Kind::Sim);
        assert!(!v.answer_ok);
        assert_eq!(v.answer, "gps -> world: refused: gps is swapping already");
    }

    #[test]
    fn parts_the_query_names_a_slot_and_a_part() {
        assert_eq!(
            parse_query(Some("slot=gps&part=world")),
            Some(("gps".into(), "world".into()))
        );
        assert_eq!(parse_query(Some("slot=gps")), None);
        assert_eq!(parse_query(Some("slot=gps&part=a%20b")), None);
        assert_eq!(parse_query(None), None);
        assert_eq!(source_word(1), "SIM");
        assert_eq!(state_word(2), "FAILED");
    }
}
