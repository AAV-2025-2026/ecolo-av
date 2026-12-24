//! What the car is reacting to (`/drivers/nav/behaviour/state`, aav_behaviour), in plain
//! words: a stop sign, a person, something in the way.
//!
//! The planner says its state and why 5 times a second, with `behaviour:=true`. The road
//! ahead's own reasons (`/ego/ahead`, [`crate::ahead::Road`]) use the same words, so
//! [`thing_ahead`] names both.

use std::str::FromStr;

/// The planner's state.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// Nothing ahead holds the car back.
    Drive,
    /// Slowing for something ahead.
    Approach,
    /// Held at it, just now standing.
    Stopped,
    /// Held.
    Wait,
    /// Let go: picking up speed again.
    Go,
    /// Held too long, or it can't go on: a person must look.
    Ask,
}

/// A state this screen doesn't know.
#[derive(Debug, Clone, PartialEq, Eq, thiserror::Error)]
#[error("no behaviour state called {0:?}")]
pub struct UnknownState(pub String);

impl FromStr for State {
    type Err = UnknownState;

    fn from_str(s: &str) -> Result<Self, Self::Err> {
        match s {
            "DRIVE" => Ok(Self::Drive),
            "APPROACH" => Ok(Self::Approach),
            "STOPPED" => Ok(Self::Stopped),
            "WAIT" => Ok(Self::Wait),
            "GO" => Ok(Self::Go),
            "ASK" => Ok(Self::Ask),
            _ => Err(UnknownState(s.to_owned())),
        }
    }
}

/// The planner's last word.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct Report {
    /// Its state; None for one this screen doesn't know.
    pub state: Option<State>,
    /// Why, as sent: `sign`, `person`, a lock's name. Empty: no reason.
    pub reason: String,
    /// What it warns of (`odometry stale`). Empty: nothing.
    pub warnings: String,
}

impl Report {
    /// From the message's key-value pairs (`-`: nothing).
    #[must_use]
    pub fn from_values<'a>(values: impl IntoIterator<Item = (&'a str, &'a str)>) -> Self {
        let said = |v: &str| if v == "-" { "" } else { v }.to_owned();
        let mut r = Self::default();
        for (key, value) in values {
            match key {
                "state" => r.state = value.parse().ok(),
                "reason" => r.reason = said(value),
                "warnings" => r.warnings = said(value),
                _ => {}
            }
        }
        r
    }
}

/// What a stop's reason is, as the name of a thing: "Stop sign". A lock's name, or a word
/// this screen doesn't know, is shown as it came.
#[must_use]
pub fn thing_ahead(reason: &str) -> String {
    match reason {
        "sign" | "stop_sign" => "Stop sign".to_owned(),
        "stop_line" => "Stop line".to_owned(),
        "obstacle" | "stop_zone" => "Something in the way".to_owned(),
        "fence" | "geofence" => "Edge of the area".to_owned(),
        "goal" => "The goal".to_owned(),
        "moving" => "Something moving".to_owned(),
        "person" => "Person".to_owned(),
        "oncoming lane" => "Oncoming traffic".to_owned(),
        "traffic" => "Traffic".to_owned(),
        "standing" => "Someone standing".to_owned(),
        "going round" => "Going round".to_owned(),
        "virtual silent" => "Virtual world silent".to_owned(),
        other => {
            let words = other.replace('_', " ");
            let mut letters = words.chars();
            letters.next().map_or_else(String::new, |first| {
                first.to_uppercase().chain(letters).collect()
            })
        }
    }
}

/// Why the car slows or waits, under the state's one word: "person ahead".
#[must_use]
pub fn why(reason: &str) -> String {
    match reason {
        "" => "no reason given".to_owned(),
        "sign" | "stop_sign" => "stop sign ahead".to_owned(),
        "stop_line" => "stop line ahead".to_owned(),
        "person" => "person ahead".to_owned(),
        "moving" => "something is moving near".to_owned(),
        "goal" => "nearly there".to_owned(),
        "oncoming lane" => "oncoming lane: waiting for a gap".to_owned(),
        "traffic" => "traffic ahead: waiting behind it".to_owned(),
        "standing" => "someone standing in the lane: waiting".to_owned(),
        "going round" => "going round slowly".to_owned(),
        "virtual silent" => "the virtual world went quiet".to_owned(),
        other => thing_ahead(other).to_lowercase(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_planners_message_reads() {
        // aav_behaviour machine.rs `diagnostic`.
        let r = Report::from_values([
            ("state", "APPROACH"),
            ("reason", "person"),
            ("cap_mps", "0.500"),
            ("left_m", "3.20"),
            ("warnings", "-"),
        ]);
        assert_eq!(r.state, Some(State::Approach));
        assert_eq!((r.reason.as_str(), r.warnings.as_str()), ("person", ""));
        let r = Report::from_values([("state", "DRIVE"), ("reason", "-")]);
        assert_eq!((r.state, r.reason.as_str()), (Some(State::Drive), ""));
    }

    #[test]
    fn an_unknown_state_is_no_state() {
        assert_eq!(Report::from_values([("state", "FLY")]).state, None);
        assert_eq!("FLY".parse::<State>(), Err(UnknownState("FLY".into())));
    }

    #[test]
    fn every_reason_has_words() {
        let reasons = ["sign", "obstacle", "fence", "goal", "moving", "stop_line"];
        for reason in reasons.into_iter().chain(["person", "new_lock"]) {
            assert!(!thing_ahead(reason).is_empty());
            assert!(!why(reason).contains('_'), "{reason}");
        }
        assert_eq!(thing_ahead("sign"), "Stop sign");
        assert_eq!(thing_ahead("new_lock"), "New lock");
        assert_eq!(why("person"), "person ahead");
        // aav_behaviour machine.rs `Reason::Oncoming`, `Reason::VirtualSilent`.
        assert_eq!(why("oncoming lane"), "oncoming lane: waiting for a gap");
        assert_eq!(thing_ahead("virtual silent"), "Virtual world silent");
        // aav_behaviour machine.rs `StopReason::Traffic`, `Standing`, `Round` (TODO 0.8 5e).
        assert_eq!(why("traffic"), "traffic ahead: waiting behind it");
        assert_eq!(thing_ahead("standing"), "Someone standing");
        assert_eq!(why("going round"), "going round slowly");
        assert_eq!(why(""), "no reason given");
    }
}
