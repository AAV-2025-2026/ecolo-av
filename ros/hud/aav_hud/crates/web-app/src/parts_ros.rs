//! The Parts tab's ROS: a node of its own, `web_parts`, on a thread of its own (the
//! digital twin, step 3). It listens to `/system/parts` and `/system/car` (both latched)
//! and, only with `--parts`, calls `/system/swap_part` for a swap the feed thread has
//! already checked ([`crate::parts::PartsTab::check`]). panel-feed's node stays as it is.

use std::{
    sync::{
        atomic::{AtomicBool, Ordering},
        mpsc::Receiver,
        Arc, Mutex,
    },
    thread::{self, JoinHandle},
    time::Duration,
};

use anyhow::Result;
use rclrs::*;
use ros_env::aav_interfaces::{
    msg::{CarInfo, Parts},
    srv::{SwapPart, SwapPart_Request, SwapPart_Response},
};

use crate::parts::{source_word, state_word, PartsNews, SlotRow};

/// How long one spin waits before looking at the swaps asked for and the stop flag.
const SPIN: Duration = Duration::from_millis(100);

/// The news this thread writes and the feed thread reads.
pub type News = Arc<Mutex<PartsNews>>;

fn news(n: &News) -> std::sync::MutexGuard<'_, PartsNews> {
    n.lock().unwrap_or_else(|p| p.into_inner())
}

/// Starts the thread. `swaps`: (slot, part) to ask the keeper for, only with `--parts`.
pub fn start(
    parts: bool,
    shared: News,
    swaps: Receiver<(String, String)>,
    stop: Arc<AtomicBool>,
) -> Result<JoinHandle<()>> {
    // No command-line arguments: the launch's remaps (__node:=web) are the other node's.
    let context = Context::new(Vec::<String>::new(), InitOptions::new())?;
    let mut executor = context.create_basic_executor();
    let node = executor.create_node("web_parts")?;
    let latched = |topic: &'static str| topic.keep_last(1).reliable().transient_local();
    let n = Arc::clone(&shared);
    let car = node.create_subscription(latched("/system/car"), move |m: CarInfo| {
        news(&n).car = Some((m.name, m.kind));
    })?;
    let n = Arc::clone(&shared);
    let slots = node.create_subscription(latched("/system/parts"), move |m: Parts| {
        news(&n).slots = Some(
            m.slots
                .into_iter()
                .map(|s| SlotRow {
                    slot: s.slot,
                    part: s.part,
                    source: source_word(s.source_kind).into(),
                    state: state_word(s.state).into(),
                    why: s.why,
                    swapped_by: s.swapped_by,
                    swapped_at: f64::from(s.swapped_at.sec)
                        + f64::from(s.swapped_at.nanosec) * 1e-9,
                    allowed: s.allowed,
                })
                .collect(),
        );
    })?;
    let client = if parts {
        Some(node.create_client::<SwapPart>("/system/swap_part")?)
    } else {
        None
    };
    Ok(thread::Builder::new().name("parts".into()).spawn(move || {
        let _keep = (car, slots);
        while !stop.load(Ordering::SeqCst) {
            let _ = executor.spin(SpinOptions::default().timeout(SPIN));
            for (slot, part) in swaps.try_iter() {
                let Some(client) = &client else { continue };
                let answer = |accepted: bool, why: String| {
                    news(&shared).answer = Some((slot.clone(), part.clone(), accepted, why));
                };
                if !client.service_is_ready().unwrap_or(false) {
                    answer(
                        false,
                        "no parts keeper on /system/swap_part (sim.launch.py keeper:=true)".into(),
                    );
                    continue;
                }
                let request = SwapPart_Request {
                    slot: slot.clone(),
                    part: part.clone(),
                    who: "web".into(),
                };
                let n = Arc::clone(&shared);
                let (s, p) = (slot.clone(), part.clone());
                let sent = client.call_then(&request, move |r: SwapPart_Response| {
                    news(&n).answer = Some((s, p, r.accepted, r.why));
                });
                if let Err(e) = sent {
                    answer(false, format!("the call failed: {e}"));
                }
            }
        }
    })?)
}
