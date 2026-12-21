//! The trace: one Chrome-JSON file per process, and the merge into one timeline.
//!
//! Each process writes its own events (ros2_tracing's idea, without LTTng):
//!
//! | Event | Chrome phase | `cat` | `args` |
//! |---|---|---|---|
//! | a subscription's callback | `X` (start, length) | `take` | `topic`, `source_us` (DDS's send stamp) |
//! | a timer's callback | `X` | `timer` | - |
//! | a publish | `i` (an instant) | `publish` | `topic` |
//!
//! Times are the wall clock in µs since 1970, as DDS's source stamp, so files from
//! several processes (and, with chrony, computers) line up. The array is left open, so a
//! file from a process that died still opens. [`merge`] joins files and draws an arrow
//! (a Chrome flow, `s` to `f`) from each publish to the take whose source stamp is
//! nearest it on the same topic. Perfetto (ui.perfetto.dev) opens the result.

use std::cell::Cell;
use std::collections::HashMap;
use std::io::{self, Write};
use std::sync::atomic::{AtomicU64, Ordering};
use std::time::{SystemTime, UNIX_EPOCH};

use serde_json::{json, Value};

/// The wall clock now, in µs since 1970.
#[must_use]
pub fn now_us() -> f64 {
    wall_us(SystemTime::now())
}

/// A wall-clock time in µs since 1970 (0 before it).
#[must_use]
pub fn wall_us(t: SystemTime) -> f64 {
    t.duration_since(UNIX_EPOCH)
        .map_or(0.0, |d| d.as_secs_f64() * 1e6)
}

/// A small number for the calling thread, the same for its whole life.
#[must_use]
pub fn thread_id() -> u64 {
    static NEXT: AtomicU64 = AtomicU64::new(1);
    thread_local!(static ID: Cell<u64> = const { Cell::new(0) });
    ID.with(|id| {
        if id.get() == 0 {
            id.set(NEXT.fetch_add(1, Ordering::Relaxed));
        }
        id.get()
    })
}

/// A topic's name as both ends write it: without the leading `/`.
#[must_use]
pub fn topic_key(topic: &str) -> &str {
    topic.trim_start_matches('/')
}

/// Writes one process's events as Chrome trace JSON.
pub struct TraceWriter<W: Write> {
    out: W,
    pid: u32,
}

impl<W: Write> TraceWriter<W> {
    /// Starts the file: the open array and the process's name.
    ///
    /// # Errors
    /// The writer's own.
    pub fn new(mut out: W, pid: u32, process: &str) -> io::Result<Self> {
        writeln!(out, "[")?;
        let mut w = Self { out, pid };
        w.event(
            &json!({"ph": "M", "name": "process_name", "pid": pid, "tid": 0,
                        "args": {"name": process}}),
        )?;
        Ok(w)
    }

    fn event(&mut self, e: &Value) -> io::Result<()> {
        serde_json::to_writer(&mut self.out, e)?;
        writeln!(self.out, ",")
    }

    /// A subscription's callback on `topic`: it started at `start_us` and ran `dur_us`;
    /// DDS stamped the message `source_us` when it was sent.
    ///
    /// # Errors
    /// The writer's own.
    pub fn take(
        &mut self,
        topic: &str,
        tid: u64,
        start_us: f64,
        dur_us: f64,
        source_us: Option<f64>,
    ) -> io::Result<()> {
        let topic = topic_key(topic);
        self.event(
            &json!({"ph": "X", "cat": "take", "name": topic, "pid": self.pid,
                           "tid": tid, "ts": start_us, "dur": dur_us,
                           "args": {"topic": topic, "source_us": source_us}}),
        )
    }

    /// A timer's callback `name`.
    ///
    /// # Errors
    /// The writer's own.
    pub fn timer(&mut self, name: &str, tid: u64, start_us: f64, dur_us: f64) -> io::Result<()> {
        self.event(
            &json!({"ph": "X", "cat": "timer", "name": name, "pid": self.pid,
                           "tid": tid, "ts": start_us, "dur": dur_us}),
        )
    }

    /// A publish on `topic` at `ts_us`.
    ///
    /// # Errors
    /// The writer's own.
    pub fn publish(&mut self, topic: &str, tid: u64, ts_us: f64) -> io::Result<()> {
        let topic = topic_key(topic);
        self.event(
            &json!({"ph": "i", "s": "t", "cat": "publish", "name": topic,
                           "pid": self.pid, "tid": tid, "ts": ts_us,
                           "args": {"topic": topic}}),
        )
    }

    /// What has been written so far (tests and in-memory traces).
    #[must_use]
    pub fn out_ref(&self) -> &W {
        &self.out
    }

    /// Sends what is buffered on to the file.
    ///
    /// # Errors
    /// The writer's own.
    pub fn flush(&mut self) -> io::Result<()> {
        self.out.flush()
    }
}

/// Reads one trace file: an array, open or closed (a trailing comma allowed), or an object
/// with `traceEvents`.
///
/// # Errors
/// When the text is not one of those.
pub fn parse(text: &str) -> Result<Vec<Value>, serde_json::Error> {
    let t = text.trim();
    if t.starts_with('{') {
        let v: Value = serde_json::from_str(t)?;
        return Ok(match v.get("traceEvents") {
            Some(Value::Array(a)) => a.clone(),
            _ => Vec::new(),
        });
    }
    let body = t.trim_end_matches(']').trim_end().trim_end_matches(',');
    serde_json::from_str(&format!("{body}]"))
}

fn num(e: &Value, key: &str) -> Option<f64> {
    e.get(key).and_then(Value::as_f64)
}

fn arg<'a>(e: &'a Value, key: &str) -> Option<&'a Value> {
    e.get("args").and_then(|a| a.get(key))
}

/// What [`merge`] found.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Linked {
    /// Takes joined to their publish by an arrow.
    pub linked: usize,
    /// Takes with no publish near their source stamp (its publisher not traced).
    pub unlinked: usize,
}

/// Joins every file's events into one trace, with an arrow from each publish to each take
/// whose source stamp is within `window_us` of it on the same topic (the nearest).
#[must_use]
pub fn merge(files: Vec<Vec<Value>>, window_us: f64) -> (Value, Linked) {
    let mut events: Vec<Value> = files.into_iter().flatten().collect();
    // Each topic's publishes, by time: (ts, pid, tid).
    let mut sent: HashMap<String, Vec<(f64, Value, Value)>> = HashMap::new();
    for e in &events {
        if e.get("cat").and_then(Value::as_str) == Some("publish") {
            if let (Some(topic), Some(ts)) = (arg(e, "topic").and_then(Value::as_str), num(e, "ts"))
            {
                sent.entry(topic.to_owned()).or_default().push((
                    ts,
                    e.get("pid").cloned().unwrap_or(Value::Null),
                    e.get("tid").cloned().unwrap_or(Value::Null),
                ));
            }
        }
    }
    for list in sent.values_mut() {
        list.sort_by(|a, b| a.0.total_cmp(&b.0));
    }
    let mut flows = Vec::new();
    let mut found = Linked::default();
    for e in events
        .iter()
        .filter(|e| e.get("cat").and_then(Value::as_str) == Some("take"))
    {
        let (Some(topic), Some(source), Some(ts)) = (
            arg(e, "topic").and_then(Value::as_str),
            arg(e, "source_us").and_then(Value::as_f64),
            num(e, "ts"),
        ) else {
            found.unlinked += 1;
            continue;
        };
        let nearest = sent.get(topic).and_then(|list| {
            let i = list.partition_point(|p| p.0 < source);
            [i.checked_sub(1), Some(i)]
                .into_iter()
                .flatten()
                .filter_map(|j| list.get(j))
                .min_by(|a, b| (a.0 - source).abs().total_cmp(&(b.0 - source).abs()))
                .filter(|p| (p.0 - source).abs() <= window_us)
        });
        let Some((pub_ts, pid, tid)) = nearest else {
            found.unlinked += 1;
            continue;
        };
        found.linked += 1;
        let id = found.linked;
        flows.push(json!({"ph": "s", "id": id, "cat": "flow", "name": topic,
                          "pid": pid, "tid": tid, "ts": pub_ts}));
        flows.push(
            json!({"ph": "f", "bp": "e", "id": id, "cat": "flow", "name": topic,
                          "pid": e.get("pid"), "tid": e.get("tid"), "ts": ts}),
        );
    }
    events.extend(flows);
    (
        json!({"traceEvents": events, "displayTimeUnit": "ms"}),
        found,
    )
}
