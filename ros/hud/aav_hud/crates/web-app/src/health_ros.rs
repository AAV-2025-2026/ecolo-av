//! The Health page's ROS (0.9 row 2, step 7): its own node, `web_health`, finds every
//! `/system/<node>/health` on the graph (every 2 s) and subscribes to each, handing each
//! report to [`crate::health::Health`].
//!
//! | Direction | Topic | Type |
//! |---|---|---|
//! | sub | `/system/<node>/health`, each watched node's (aav_watch, `watch:=true`) | diagnostic_msgs/DiagnosticArray |
//!
//! Best-effort, keep last 1, as the nodes send them: nothing here can hold a node back.
//! It publishes nothing, serves nothing and calls nothing.

use std::{
    any::Any,
    collections::BTreeSet,
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc, PoisonError,
    },
    thread::{self, JoinHandle},
    time::{Duration, Instant},
};

use anyhow::Result;
use rclrs::*;
use ros_env::diagnostic_msgs::msg::DiagnosticArray;

use crate::health::{node_of, Shared, Status};

/// The node's name.
pub const NODE: &str = "web_health";
/// How often the graph is looked at for new health topics.
const EVERY: Duration = Duration::from_secs(2);
/// How long one spin waits, so a stop is seen.
const SPIN: Duration = Duration::from_millis(100);

/// Subscribes to `topic` (a node's health) into `health`.
fn follow(node: &Node, topic: &str, health: &Shared) -> Result<Box<dyn Any + Send>> {
    let Some(name) = node_of(topic) else {
        anyhow::bail!("{topic}: not a health topic");
    };
    let (name, health) = (name.to_owned(), Arc::clone(health));
    let sub = node.create_subscription(
        topic.qos(QoSProfile::topics_default().best_effort().keep_last(1)),
        move |m: DiagnosticArray| {
            let statuses = m
                .status
                .into_iter()
                .map(|s| Status {
                    name: s.name,
                    level: s.level,
                    message: s.message,
                    values: s.values.into_iter().map(|kv| (kv.key, kv.value)).collect(),
                })
                .collect();
            health.lock().unwrap_or_else(PoisonError::into_inner).heard(
                &name,
                Instant::now(),
                statuses,
            );
        },
    )?;
    Ok(Box::new(sub))
}

/// Starts `web_health` on this computer's domain, until `stop`.
///
/// # Errors
/// The context or the node.
pub fn start_own(health: Shared, stop: &Arc<AtomicBool>) -> Result<JoinHandle<()>> {
    // No command-line arguments: the launch's remaps (__node:=web) are the other node's.
    let context = Context::new(Vec::<String>::new(), InitOptions::new())?;
    let mut executor = context.create_basic_executor();
    let node = executor.create_node(NODE)?;
    let finder_stop = Arc::clone(stop);
    let finder_node = node.clone();
    thread::Builder::new()
        .name("health".into())
        .spawn(move || {
            let mut followed = BTreeSet::new();
            let mut keep: Vec<Box<dyn Any + Send>> = Vec::new();
            while !finder_stop.load(Ordering::SeqCst) {
                if let Ok(topics) = finder_node.get_topic_names_and_types() {
                    for topic in topics.keys().filter(|t| node_of(t).is_some()) {
                        if followed.contains(topic) {
                            continue;
                        }
                        match follow(&finder_node, topic, &health) {
                            Ok(sub) => {
                                keep.push(sub);
                                followed.insert(topic.clone());
                            }
                            Err(e) => eprintln!("aav_web: the Health page's {topic}: {e:#}"),
                        }
                    }
                }
                thread::sleep(EVERY);
            }
        })?;
    let stop = Arc::clone(stop);
    Ok(thread::Builder::new()
        .name("health-ros".into())
        .spawn(move || {
            let _keep = node;
            while !stop.load(Ordering::SeqCst) {
                let _ = executor.spin(SpinOptions::default().timeout(SPIN));
            }
        })?)
}
