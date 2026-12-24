//! Everything one node watches, and its window's report.

use std::collections::BTreeMap;
use std::fmt::Write as _;
use std::time::{Duration, Instant};

use crate::{CallbackStats, Item, Level, ProcessStats, Report, Take, TopicStats};

/// One node's topics, callbacks, publishes and process, one window at a time.
#[derive(Debug)]
pub struct Watcher {
    topics: BTreeMap<String, TopicStats>,
    callbacks: BTreeMap<String, (CallbackStats, Option<Duration>)>,
    sent: BTreeMap<String, u64>,
    process: ProcessStats,
    start: Instant,
}

fn ms(d: Duration) -> String {
    let mut s = String::new();
    let _ = write!(s, "{:.3}", d.as_secs_f64() * 1e3);
    s
}

fn opt_ms(d: Option<Duration>) -> String {
    d.map_or_else(|| "-".to_owned(), ms)
}

impl Watcher {
    /// Starts the first window at `now`.
    #[must_use]
    pub fn new(now: Instant) -> Self {
        Self {
            topics: BTreeMap::new(),
            callbacks: BTreeMap::new(),
            sent: BTreeMap::new(),
            process: ProcessStats::new(),
            start: now,
        }
    }

    /// A message taken on `topic` at `now`.
    pub fn took(&mut self, topic: &str, now: Instant, take: &Take) {
        self.topics
            .entry(topic.to_owned())
            .or_default()
            .took(now, take);
    }

    /// The callback `name` ran for `run`; `budget` is how long it may (a timer's period).
    pub fn ran(&mut self, name: &str, run: Duration, budget: Option<Duration>) {
        let entry = self.callbacks.entry(name.to_owned()).or_default();
        entry.1 = budget;
        entry.0.ran(run, budget);
    }

    /// One message sent on `topic`.
    pub fn sent(&mut self, topic: &str) {
        *self.sent.entry(topic.to_owned()).or_default() += 1;
    }

    /// The window since the last report, and a new one from `now`.
    pub fn report(&mut self, now: Instant) -> Report {
        let length = now.saturating_duration_since(self.start);
        self.start = now;
        let mut items = Vec::new();
        for (name, stats) in &mut self.topics {
            let r = stats.window(length);
            let level = if r.lost > 0 { Level::Warn } else { Level::Ok };
            items.push(Item {
                name: format!("topic {name}"),
                level,
                message: format!(
                    "{:.1} Hz, age {} ms, lost {}",
                    r.hz,
                    opt_ms(r.age_mean),
                    r.lost
                ),
                values: vec![
                    ("count".into(), r.count.to_string()),
                    ("hz".into(), format!("{:.2}", r.hz)),
                    ("gap_max_ms".into(), opt_ms(r.gap_max)),
                    ("age_mean_ms".into(), opt_ms(r.age_mean)),
                    ("age_max_ms".into(), opt_ms(r.age_max)),
                    ("lost".into(), r.lost.to_string()),
                ],
            });
        }
        for (name, (stats, budget)) in &mut self.callbacks {
            let r = stats.window();
            let level = if r.overruns > 0 {
                Level::Warn
            } else {
                Level::Ok
            };
            items.push(Item {
                name: format!("callback {name}"),
                level,
                message: format!(
                    "{} runs, max {} ms, {} overruns",
                    r.count,
                    opt_ms(r.run_max),
                    r.overruns
                ),
                values: vec![
                    ("count".into(), r.count.to_string()),
                    ("run_mean_ms".into(), opt_ms(r.run_mean)),
                    ("run_max_ms".into(), opt_ms(r.run_max)),
                    ("budget_ms".into(), opt_ms(*budget)),
                    ("overruns".into(), r.overruns.to_string()),
                ],
            });
        }
        for (topic, count) in &mut self.sent {
            items.push(Item {
                name: format!("sent {topic}"),
                level: Level::Ok,
                message: format!("{count} sent"),
                values: vec![("count".into(), count.to_string())],
            });
            *count = 0;
        }
        if let Some(p) = self.process.window(now) {
            items.push(Item {
                name: "process".into(),
                level: Level::Ok,
                message: format!("CPU {:.1} %, {:.1} MB", p.cpu_pct, p.rss_mb),
                values: vec![
                    ("cpu_pct".into(), format!("{:.1}", p.cpu_pct)),
                    ("rss_mb".into(), format!("{:.1}", p.rss_mb)),
                ],
            });
        }
        Report { items }
    }
}
