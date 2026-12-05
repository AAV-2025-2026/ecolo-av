//! How old an input is: Nav2's controller waits `costmap_update_timeout` for a current
//! costmap, then fails the path (CONTROLLER_TIMED_OUT). The node keeps the costmap's
//! arrival time here and checks it each tick. The same rule as `aav_costmap`'s
//! `costmap::age` (this crate takes no dependencies). Times are seconds on one clock.

use std::fmt;

/// When an input last arrived.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Arrival {
    at: Option<f64>,
}

/// An input too old to act on.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Stale {
    /// s waited: since it last arrived, or since the wait began if that is later.
    pub waited: f64,
    /// s allowed.
    pub limit: f64,
    /// It never arrived.
    pub never: bool,
}

impl fmt::Display for Stale {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        if self.never {
            write!(
                f,
                "none in {:.2} s (limit {:.2} s)",
                self.waited, self.limit
            )
        } else {
            write!(f, "{:.2} s old (limit {:.2} s)", self.waited, self.limit)
        }
    }
}

impl Arrival {
    /// Nothing has arrived yet.
    #[must_use]
    pub const fn new() -> Self {
        Self { at: None }
    }

    /// It arrived at `now`.
    pub fn mark(&mut self, now: f64) {
        self.at = Some(now);
    }

    /// s since it last arrived; `None` if it never did.
    #[must_use]
    pub fn age(&self, now: f64) -> Option<f64> {
        self.at.map(|at| now - at)
    }

    /// Nav2's wait for a current input, for a path that began at `since`: counted from
    /// the last arrival or from `since`, whichever is later, so a path gets `limit` s for
    /// its first costmap. `Err` once that is over `limit`.
    ///
    /// # Errors
    ///
    /// [`Stale`], with how long it waited, once that is over `limit`.
    pub fn check(&self, now: f64, since: f64, limit: f64) -> Result<(), Stale> {
        let from = self.at.map_or(since, |at| at.max(since));
        let waited = now - from;
        if waited <= limit {
            Ok(())
        } else {
            Err(Stale {
                waited,
                limit,
                never: self.at.is_none(),
            })
        }
    }

    /// [`Arrival::check`], holding the car instead of failing at once (ours): a costmap
    /// over `limit` old holds it at zero for up to `wait` s, then fails the goal. 4 Dec:
    /// at a goal's start (the planner and the costmap busy with the new goal); 5 Dec:
    /// mid-goal too (four cars on a busy computer: MPPI goals failed, error 107, on a
    /// costmap a moment late). A stale costmap never lets the car move: zero is sent
    /// while it waits, as Nav2 sends before it fails.
    ///
    /// # Errors
    ///
    /// [`Stale`], with how long it waited, once that is over `wait`.
    pub fn check_holding(
        &self,
        now: f64,
        since: f64,
        limit: f64,
        wait: f64,
    ) -> Result<Freshness, Stale> {
        match self.check(now, since, limit) {
            Ok(()) => Ok(Freshness::Current),
            Err(stale) if stale.waited <= wait.max(limit) => Ok(Freshness::Waiting(stale)),
            Err(stale) => Err(Stale {
                limit: wait.max(limit),
                ..stale
            }),
        }
    }
}

/// A costmap's age on a path ([`Arrival::check_holding`]).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Freshness {
    /// Within the limit: drive.
    Current,
    /// Over the limit, within the wait: zero until a current one comes.
    Waiting(Stale),
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_path_gets_the_limit_then_fails_on_a_stale_costmap() {
        let mut a = Arrival::new();
        assert_eq!(a.age(1.0), None);
        // No costmap yet: the path's first `limit` s are allowed.
        assert!(a.check(10.5, 10.0, 0.8).is_ok());
        let e = a.check(10.9, 10.0, 0.8).unwrap_err();
        assert!(e.never, "{e}");
        // Costmaps every 0.5 s: fine.
        for i in 0..10 {
            let t = 11.0 + 0.5 * f64::from(i);
            a.mark(t);
            assert!(a.check(t + 0.49, 10.0, 0.8).is_ok());
        }
        // They stop: the path fails once the last is over the limit old.
        assert!(a.check(15.5 + 0.79, 10.0, 0.8).is_ok());
        let e = a.check(15.5 + 0.81, 10.0, 0.8).unwrap_err();
        assert!(!e.never);
        assert!((e.waited - 0.81).abs() < 1e-9, "{e}");
        assert_eq!(a.age(16.0), Some(0.5));
    }

    #[test]
    fn a_late_costmap_holds_the_car_and_then_fails() {
        // Two-car runs 1 and 11 (4 Dec): a costmap 0.86 s old, a second after the goal,
        // failed it (error 107) with the car still standing.
        let mut a = Arrival::new();
        a.mark(394.76);
        let (since, limit, wait) = (394.63, 0.8, 2.0);
        assert_eq!(
            a.check(395.62, since, limit).map_err(|e| e.never),
            Err(false)
        );
        match a.check_holding(395.62, since, limit, wait) {
            Ok(Freshness::Waiting(s)) => assert!((s.waited - 0.86).abs() < 1e-9, "{s}"),
            other => panic!("{other:?}"),
        }
        // The next costmap comes: drive.
        a.mark(395.70);
        assert_eq!(
            a.check_holding(395.75, since, limit, wait),
            Ok(Freshness::Current)
        );
        // None comes for longer than the wait: the path fails, saying the wait.
        let e = a.check_holding(397.80, since, limit, wait).unwrap_err();
        assert!((e.limit - 2.0).abs() < 1e-9 && !e.never, "{e}");
        // Never shorter than the limit itself.
        assert_eq!(
            a.check_holding(396.55, since, limit, 0.1)
                .map_err(|e| e.limit),
            Err(0.8)
        );
        // Mid-goal (5 Dec), the same: the last costmap 0.9 s old holds the car at zero,
        // a current one lets it go on, none for over the wait fails the path.
        a.mark(420.0);
        assert!(matches!(
            a.check_holding(420.9, since, limit, wait),
            Ok(Freshness::Waiting(_))
        ));
        a.mark(421.0);
        assert_eq!(
            a.check_holding(421.1, since, limit, wait),
            Ok(Freshness::Current)
        );
        assert!(a.check_holding(423.1, since, limit, wait).is_err());
    }
}
