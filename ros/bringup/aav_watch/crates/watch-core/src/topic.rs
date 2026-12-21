//! One topic, as one node takes it.

use std::collections::HashMap;
use std::time::{Duration, Instant};

/// One message taken: what DDS said about it.
#[derive(Clone, Debug, Default)]
pub struct Take {
    /// Received minus sent, both DDS's wall-clock stamps; `None` when the RMW gives none.
    pub age: Option<Duration>,
    /// The publisher, as a small key (its GID hashed); with `seq`, finds lost messages.
    pub publisher: u64,
    /// The publisher's sequence number; 0 when the RMW doesn't fill it.
    pub seq: u64,
}

/// A window's numbers for one topic.
#[derive(Clone, Debug, PartialEq)]
pub struct TopicReport {
    /// Messages taken in the window.
    pub count: u64,
    /// Messages a second.
    pub hz: f64,
    /// The largest gap between two takes in the window.
    pub gap_max: Option<Duration>,
    /// Mean transport age.
    pub age_mean: Option<Duration>,
    /// Largest transport age.
    pub age_max: Option<Duration>,
    /// Messages lost: sequence numbers skipped, summed over the publishers.
    pub lost: u64,
}

/// Counts one topic's takes; [`TopicStats::window`] ends a window.
#[derive(Debug, Default)]
pub struct TopicStats {
    last: Option<Instant>,
    count: u64,
    gap_max: Option<Duration>,
    age_sum: Duration,
    age_count: u32,
    age_max: Option<Duration>,
    lost: u64,
    seq: HashMap<u64, u64>,
}

impl TopicStats {
    /// Counts one message taken at `now`.
    pub fn took(&mut self, now: Instant, take: &Take) {
        if let Some(last) = self.last {
            let gap = now.saturating_duration_since(last);
            self.gap_max = Some(self.gap_max.map_or(gap, |g| g.max(gap)));
        }
        self.last = Some(now);
        self.count += 1;
        if let Some(age) = take.age {
            self.age_sum += age;
            self.age_count += 1;
            self.age_max = Some(self.age_max.map_or(age, |a| a.max(age)));
        }
        if take.seq > 0 {
            if let Some(prev) = self.seq.insert(take.publisher, take.seq) {
                // A publisher that restarts (or a reordering) goes back: not a loss.
                self.lost += take.seq.saturating_sub(prev).saturating_sub(1);
            }
        }
    }

    /// The window's numbers over `length`, and a new window (the last take is kept, so the
    /// next gap spans the windows' edge).
    pub fn window(&mut self, length: Duration) -> TopicReport {
        let secs = length.as_secs_f64();
        let report = TopicReport {
            count: self.count,
            hz: if secs > 0.0 {
                self.count as f64 / secs
            } else {
                0.0
            },
            gap_max: self.gap_max,
            age_mean: (self.age_count > 0).then(|| self.age_sum / self.age_count),
            age_max: self.age_max,
            lost: self.lost,
        };
        *self = Self {
            last: self.last,
            seq: std::mem::take(&mut self.seq),
            ..Self::default()
        };
        report
    }
}
