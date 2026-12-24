//! The guard: the stop zone run on twist_mux's output (`/control/cmd_vel`), for every
//! program, not only navigation (Ben, 24 Dec: the audit's A14, A16, A57).
//!
//! Its stop is a lock (through a stop hold), so a stop silences twist_mux: no more
//! commands come to judge. The guard then judges the last moving command again, so the
//! lock lets go once that box stays clear.
//!
//! | Comes in | Judged |
//! |---|---|
//! | a moving command | that command; it is remembered |
//! | a zero command, while clear | nothing: a car standing still near a wall is no danger |
//! | a zero command or silence, after a stop | the last moving command, at each tick, once it is [`QUIET`] s old |

use crate::Command;

/// How long (s) after the last moving command the guard starts judging it again.
pub const QUIET: f64 = 0.1;

/// What the guard has seen.
#[derive(Debug, Clone, Default)]
pub struct Guard {
    /// The last moving command, and when it came.
    last: Option<(f64, Command)>,
    /// The last decision was a stop.
    stopped: bool,
}

impl Guard {
    /// A guard that has seen nothing.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// A command came at `now`: the one to judge, or `None` (a zero one).
    pub fn command(&mut self, now: f64, cmd: Command) -> Option<Command> {
        if cmd.is_zero() {
            return None;
        }
        self.last = Some((now, cmd));
        Some(cmd)
    }

    /// A tick at `now`: after a stop, the last moving command to judge again once it is
    /// [`QUIET`] s old.
    #[must_use]
    pub fn due(&self, now: f64) -> Option<Command> {
        match self.last {
            Some((at, cmd)) if self.stopped && now - at >= QUIET => Some(cmd),
            _ => None,
        }
    }

    /// The zone's decision on the command just judged.
    pub fn judged(&mut self, stop: bool) {
        self.stopped = stop;
    }

    /// The last decision was a stop.
    #[must_use]
    pub fn stopped(&self) -> bool {
        self.stopped
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const AHEAD: Command = Command { x: 1.0, turn: 0.0 };

    #[test]
    fn a_moving_command_is_judged_and_kept() {
        let mut g = Guard::new();
        assert_eq!(g.command(0.0, AHEAD), Some(AHEAD));
        assert_eq!(g.due(1.0), None, "clear: nothing judged again");
    }

    #[test]
    fn a_zero_command_is_never_judged_itself() {
        let mut g = Guard::new();
        assert_eq!(g.command(0.0, Command::STOP), None);
        assert_eq!(g.due(1.0), None, "no moving command yet");
    }

    #[test]
    fn after_a_stop_the_last_moving_command_is_judged_again() {
        let mut g = Guard::new();
        g.command(0.0, AHEAD);
        g.judged(true);
        assert_eq!(g.due(0.05), None, "still coming: judged as it comes");
        assert_eq!(g.due(QUIET), Some(AHEAD));
        assert_eq!(g.command(0.2, Command::STOP), None);
        assert_eq!(g.due(0.3), Some(AHEAD), "zeros don't end the stop");
        g.judged(false);
        assert_eq!(g.due(0.4), None, "clear: done");
    }

    #[test]
    fn a_new_direction_replaces_the_old() {
        let back = Command { x: -0.5, turn: 0.0 };
        let mut g = Guard::new();
        g.command(0.0, AHEAD);
        g.judged(true);
        g.command(1.0, back);
        assert_eq!(g.due(1.2), Some(back));
    }
}
