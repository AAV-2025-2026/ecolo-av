//! The Health page's store (0.9 row 2, step 7; docs/designs/2026-12-21_watching-ros.md):
//! each watched node's last `/system/<node>/health`, kept by node, served as JSON at
//! `GET /api/health`. No ROS here: [`crate::health_ros`] hands each message in.
//!
//! A node's report is one status per part (aav_watch's `watch-core` `Report`), named
//! `<node>: topic <t>`, `<node>: callback <c>`, `<node>: sent <t>` or `<node>: process`.
//! Read only: the page shows what the nodes say, it never asks them anything.

use std::collections::BTreeMap;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use serde_json::{json, Map, Value};

/// A node whose last report is older than this is shown as quiet.
pub const QUIET: Duration = Duration::from_secs(3);
/// A node not heard for this long is dropped from the page.
pub const FORGET: Duration = Duration::from_secs(30);

/// One status of a node's report.
#[derive(Clone, Debug, PartialEq)]
pub struct Status {
    /// `topic vehicle/odom`, `callback tick`, `sent system/algorithms` or `process`.
    pub name: String,
    /// diagnostic_msgs' level: 0 OK, 1 WARN, 2 ERROR, 3 STALE.
    pub level: u8,
    /// The one line.
    pub message: String,
    /// The numbers, as the node wrote them.
    pub values: Vec<(String, String)>,
}

/// Every watched node's last report.
#[derive(Debug, Default)]
pub struct Health {
    nodes: BTreeMap<String, (Instant, Vec<Status>)>,
}

/// The store, shared between the ROS thread and the web server.
pub type Shared = Arc<Mutex<Health>>;

/// The node's name in `/system/<node>/health`, or `None` for any other topic.
#[must_use]
pub fn node_of(topic: &str) -> Option<&str> {
    let node = topic.strip_prefix("/system/")?.strip_suffix("/health")?;
    (!node.is_empty() && !node.contains('/')).then_some(node)
}

impl Health {
    /// An empty store, to share.
    #[must_use]
    pub fn shared() -> Shared {
        Arc::default()
    }

    /// A report from `node`, heard at `now`. The `<node>: ` before each name is dropped.
    pub fn heard(&mut self, node: &str, now: Instant, statuses: Vec<Status>) {
        let prefix = format!("{node}: ");
        let statuses = statuses
            .into_iter()
            .map(|mut s| {
                if let Some(rest) = s.name.strip_prefix(&prefix) {
                    s.name = rest.to_owned();
                }
                s
            })
            .collect();
        self.nodes.insert(node.to_owned(), (now, statuses));
    }

    /// The page's JSON at `now`: each node (by name) with its topics, callbacks, what it
    /// sent and its process; nodes not heard for [`FORGET`] are dropped first.
    pub fn json(&mut self, now: Instant) -> Value {
        self.nodes
            .retain(|_, (at, _)| now.saturating_duration_since(*at) < FORGET);
        let nodes: Vec<Value> = self
            .nodes
            .iter()
            .map(|(node, (at, statuses))| {
                let age = now.saturating_duration_since(*at);
                let mut parts: BTreeMap<&str, Vec<Value>> = BTreeMap::new();
                for s in statuses {
                    let (kind, name) = s.name.split_once(' ').unwrap_or((s.name.as_str(), ""));
                    let values: Map<String, Value> = s
                        .values
                        .iter()
                        .map(|(k, v)| (k.clone(), Value::String(v.clone())))
                        .collect();
                    parts.entry(kind).or_default().push(json!({
                        "name": name, "level": s.level, "message": s.message, "values": values,
                    }));
                }
                let take = |k: &str| parts.get(k).cloned().unwrap_or_default();
                json!({
                    "node": node,
                    "age_s": age.as_secs_f64(),
                    "quiet": age > QUIET,
                    "warn": statuses.iter().any(|s| s.level > 0),
                    "topics": take("topic"),
                    "callbacks": take("callback"),
                    "sent": take("sent"),
                    "process": take("process").into_iter().next(),
                })
            })
            .collect();
        json!({ "nodes": nodes, "quiet_after_s": QUIET.as_secs_f64() })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn status(name: &str, level: u8, values: &[(&str, &str)]) -> Status {
        Status {
            name: name.to_owned(),
            level,
            message: String::new(),
            values: values
                .iter()
                .map(|(k, v)| ((*k).to_owned(), (*v).to_owned()))
                .collect(),
        }
    }

    #[test]
    fn the_node_is_in_the_topics_name() {
        assert_eq!(node_of("/system/run_info/health"), Some("run_info"));
        assert_eq!(node_of("/system/algorithms"), None);
        assert_eq!(node_of("/system//health"), None);
        assert_eq!(node_of("/system/a/b/health"), None);
        assert_eq!(node_of("/localization/health"), None);
    }

    #[test]
    fn a_report_is_grouped_by_part() {
        let t0 = Instant::now();
        let mut h = Health::default();
        h.heard(
            "localization_health",
            t0,
            vec![
                status(
                    "localization_health: topic sensors/imu/data",
                    0,
                    &[("hz", "49.20")],
                ),
                status(
                    "localization_health: callback tick",
                    1,
                    &[("overruns", "1")],
                ),
                status("localization_health: process", 0, &[("cpu_pct", "1.0")]),
            ],
        );
        let j = h.json(t0 + Duration::from_secs(1));
        let n = &j["nodes"][0];
        assert_eq!(n["node"], "localization_health");
        assert_eq!(n["quiet"], false);
        assert_eq!(n["warn"], true);
        assert_eq!(n["topics"][0]["name"], "sensors/imu/data");
        assert_eq!(n["topics"][0]["values"]["hz"], "49.20");
        assert_eq!(n["callbacks"][0]["name"], "tick");
        assert_eq!(n["process"]["values"]["cpu_pct"], "1.0");
        assert_eq!(n["sent"].as_array().map(Vec::len), Some(0));
    }

    #[test]
    fn quiet_then_forgotten() {
        let t0 = Instant::now();
        let mut h = Health::default();
        h.heard("run_info", t0, vec![status("run_info: process", 0, &[])]);
        assert_eq!(
            h.json(t0 + Duration::from_secs(5))["nodes"][0]["quiet"],
            true
        );
        assert_eq!(
            h.json(t0 + FORGET)["nodes"].as_array().map(Vec::len),
            Some(0)
        );
    }
}
