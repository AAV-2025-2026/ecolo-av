//! The e-stop as a state (the audit, 23 Dec, row 1.3): pressed by anyone, cleared only by
//! a person, never by a stray `false`.
//!
//! Before, the e-stop was a message: twist_mux, ego and each bridge kept their own flag,
//! starting clear, so a node that restarted had forgotten it, and any `false` from anywhere
//! cleared it. [`Estop`] is the one owner: a press (`true` on `/safety/estop`) latches it,
//! a `false` there changes nothing, and only [`Estop::clear`] (a person, through the
//! keeper's service) lets go. [`Estop::saved`] and [`Estop::restore`] carry it across a
//! restart in a small file.

use std::fmt;

/// Why a clear was refused.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Refused {
    /// A press came less than `still_pressed` s ago: someone is still pressing.
    StillPressed {
        /// s since the last press.
        since: f64,
    },
}

impl fmt::Display for Refused {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Refused::StillPressed { since } => write!(
                f,
                "the e-stop was pressed {since:.1} s ago: still being pressed? Let go first"
            ),
        }
    }
}

impl std::error::Error for Refused {}

/// What a message on `/safety/estop` did.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Heard {
    /// A press: now pressed (it may have been already).
    Pressed,
    /// A `false`: ignored; only a person's clear lets go.
    IgnoredFalse,
}

/// The e-stop: pressed or not, and when it was last pressed.
#[derive(Debug, Clone, PartialEq)]
pub struct Estop {
    pressed: bool,
    last_press: Option<f64>,
    still_pressed: f64,
}

/// The file's word for a pressed e-stop.
const PRESSED: &str = "pressed";

impl Estop {
    /// Clear, refusing a clear within `still_pressed` s of a press (a NaN or negative
    /// time is taken as 0).
    #[must_use]
    pub fn new(still_pressed: f64) -> Self {
        Estop {
            pressed: false,
            last_press: None,
            still_pressed: if still_pressed.is_finite() {
                still_pressed.max(0.0)
            } else {
                0.0
            },
        }
    }

    /// True while the car must not move.
    #[must_use]
    pub fn pressed(&self) -> bool {
        self.pressed
    }

    /// A message on `/safety/estop` at `now` s.
    pub fn heard(&mut self, now: f64, data: bool) -> Heard {
        if data {
            self.pressed = true;
            self.last_press = Some(now);
            Heard::Pressed
        } else {
            Heard::IgnoredFalse
        }
    }

    /// A person clears it at `now` s. Clearing a clear e-stop succeeds too.
    ///
    /// # Errors
    /// [`Refused::StillPressed`] within `still_pressed` s of the last press.
    pub fn clear(&mut self, now: f64) -> Result<(), Refused> {
        if let Some(at) = self.last_press {
            let since = now - at;
            if self.pressed && since < self.still_pressed {
                return Err(Refused::StillPressed { since });
            }
        }
        self.pressed = false;
        Ok(())
    }

    /// The file's text for this state: `pressed`, or empty.
    #[must_use]
    pub fn saved(&self) -> &'static str {
        if self.pressed {
            PRESSED
        } else {
            ""
        }
    }

    /// Back from a file's text: pressed if it says so. A press restored has no time, so
    /// a person may clear it at once.
    pub fn restore(&mut self, text: &str) {
        self.pressed = text.trim() == PRESSED;
        self.last_press = None;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_press_latches_and_a_false_never_clears_it() {
        let mut e = Estop::new(1.0);
        assert!(!e.pressed());
        assert_eq!(e.heard(0.0, true), Heard::Pressed);
        for t in 1..20 {
            assert_eq!(e.heard(f64::from(t), false), Heard::IgnoredFalse);
            assert!(e.pressed());
        }
    }

    #[test]
    fn only_a_clear_lets_go_and_not_while_still_pressed() {
        let mut e = Estop::new(1.0);
        e.heard(10.0, true);
        e.heard(10.4, true); // pixi run estop sends five in 0.5 s
        assert_eq!(e.clear(10.9), Err(Refused::StillPressed { since: 0.5 }));
        assert!(e.pressed());
        assert_eq!(e.clear(11.5), Ok(()));
        assert!(!e.pressed());
        assert_eq!(e.clear(12.0), Ok(()), "clearing a clear one is fine");
    }

    #[test]
    fn a_restart_remembers_a_press() {
        let mut e = Estop::new(1.0);
        e.heard(0.0, true);
        let mut again = Estop::new(1.0);
        again.restore(e.saved());
        assert!(again.pressed());
        assert_eq!(
            again.clear(0.0),
            Ok(()),
            "no press time: a person may clear at once"
        );
        let mut clear = Estop::new(1.0);
        clear.restore(Estop::new(1.0).saved());
        assert!(!clear.pressed());
        clear.restore("rubbish");
        assert!(!clear.pressed());
    }

    #[test]
    fn a_bad_still_pressed_time_is_zero() {
        let mut e = Estop::new(f64::NAN);
        e.heard(0.0, true);
        assert_eq!(e.clear(0.0), Ok(()));
    }
}
