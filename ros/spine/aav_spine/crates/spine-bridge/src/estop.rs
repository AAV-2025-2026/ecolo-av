//! The e-stop as the bridge sees it (the audit, 23 Dec, row 1.3); the same rule as
//! aav_legacy's legacy-bridge `estop` (each bridge its own workspace).
//!
//! `aav_safety`'s `estop_keeper` owns the e-stop and says it on `/safety/estop/state` ten
//! times a second. Once that has been heard it decides: true, or silent for longer than
//! [`SILENT`], is pressed, and a `false` on `/safety/estop` no longer clears anything. A
//! press heard on `/safety/estop` brakes at once and holds for [`SILENT`] while the keeper
//! takes it. Never heard (a stack without the keeper): `/safety/estop` alone, as before.

/// s: the keeper's state older than this is a press; a raw press holds this long by itself.
pub const SILENT: f64 = 0.5;

/// What the bridge has heard of the e-stop. Times are seconds on the bridge's own clock.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct EstopView {
    raw: bool,
    press: Option<f64>,
    state: Option<(bool, f64)>,
}

impl EstopView {
    /// A message on `/safety/estop` at `now`.
    pub fn raw(&mut self, now: f64, data: bool) {
        self.raw = data;
        if data {
            self.press = Some(now);
        }
    }

    /// A message on `/safety/estop/state` at `now`.
    pub fn state(&mut self, now: f64, data: bool) {
        self.state = Some((data, now));
    }

    /// True while the car must brake.
    #[must_use]
    pub fn pressed(&self, now: f64) -> bool {
        let within = |at: f64| now - at <= SILENT;
        let pressed_now = self.press.is_some_and(within);
        match self.state {
            Some((pressed, at)) => pressed || !within(at) || pressed_now,
            None => self.raw,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn without_the_keeper_it_is_the_raw_topic_as_before() {
        let mut e = EstopView::default();
        assert!(!e.pressed(0.0));
        e.raw(1.0, true);
        assert!(e.pressed(10.0));
        e.raw(11.0, false);
        assert!(!e.pressed(11.0));
    }

    #[test]
    fn once_the_keeper_speaks_a_stray_false_clears_nothing() {
        let mut e = EstopView::default();
        e.state(0.0, false);
        e.raw(0.1, true);
        assert!(e.pressed(0.1), "a press brakes at once");
        e.state(0.15, false); // said just before the keeper took the press
        e.raw(0.2, false);
        assert!(e.pressed(0.3), "held while the keeper takes it");
        e.state(0.3, true);
        e.state(1.0, true);
        assert!(e.pressed(1.0));
        e.state(5.0, false); // a person cleared it
        assert!(!e.pressed(5.0));
    }

    #[test]
    fn a_silent_keeper_is_a_press() {
        let mut e = EstopView::default();
        e.state(0.0, false);
        assert!(!e.pressed(0.4));
        assert!(e.pressed(0.6));
    }
}
