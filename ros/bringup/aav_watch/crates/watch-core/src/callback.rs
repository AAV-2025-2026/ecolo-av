//! One callback: how long it ran, against how long it may.

use std::time::Duration;

/// A window's numbers for one callback.
#[derive(Clone, Debug, PartialEq)]
pub struct CallbackReport {
    /// Runs in the window.
    pub count: u64,
    /// Mean run time.
    pub run_mean: Option<Duration>,
    /// Longest run.
    pub run_max: Option<Duration>,
    /// Runs longer than the budget (a timer's period).
    pub overruns: u64,
}

/// Counts one callback's runs; [`CallbackStats::window`] ends a window.
#[derive(Debug, Default)]
pub struct CallbackStats {
    count: u64,
    sum: Duration,
    max: Option<Duration>,
    overruns: u64,
}

impl CallbackStats {
    /// Counts one run of `run`; over `budget` (when there is one) is an overrun.
    pub fn ran(&mut self, run: Duration, budget: Option<Duration>) {
        self.count += 1;
        self.sum += run;
        self.max = Some(self.max.map_or(run, |m| m.max(run)));
        if budget.is_some_and(|b| run > b) {
            self.overruns += 1;
        }
    }

    /// The window's numbers, and a new window.
    pub fn window(&mut self) -> CallbackReport {
        let report = CallbackReport {
            count: self.count,
            run_mean: u32::try_from(self.count)
                .ok()
                .filter(|&n| n > 0)
                .map(|n| self.sum / n),
            run_max: self.max,
            overruns: self.overruns,
        };
        *self = Self::default();
        report
    }
}
