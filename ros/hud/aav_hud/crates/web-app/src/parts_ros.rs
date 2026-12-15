//! The Parts tab's ROS: a node of its own, `web_parts`, on a thread of its own (the
//! digital twin, step 3). It listens to `/system/parts`, `/system/car` and
//! `/system/algorithms` (all latched)
//! and, only with `--parts`, calls `/system/swap_part` for a swap the feed thread has
//! already checked ([`crate::parts::PartsTab::check`]). panel-feed's node stays as it is.
//! The two latched topics also go to the car picker ([`crate::cars::Cars`]): the page's own
//! car, its name, colour, kind and parts (the screens in the browser, step 2, R7).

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
use ros_env::{
    aav_interfaces::{
        msg::{CarInfo, Parts},
        srv::{SwapPart, SwapPart_Request, SwapPart_Response},
    },
    diagnostic_msgs::msg::DiagnosticStatus,
    std_srvs::srv::{SetBool, SetBool_Request, SetBool_Response},
};

use crate::{
    cars::Cars,
    parts::{source_word, state_word, PartsNews, SlotRow},
};
use world_core::cars::{Announcement, Part};

/// How long one spin waits before looking at the swaps asked for and the stop flag.
const SPIN: Duration = Duration::from_millis(100);

/// The news this thread writes and the feed thread reads.
pub type News = Arc<Mutex<PartsNews>>;

fn news(n: &News) -> std::sync::MutexGuard<'_, PartsNews> {
    n.lock().unwrap_or_else(|p| p.into_inner())
}

/// `/system/car` as the car picker hears it.
pub fn announcement(m: &CarInfo) -> Announcement {
    Announcement {
        name: m.name.clone(),
        colour: m.colour.clone(),
        kind: m.kind,
        domain: m.domain,
        car_file: m.car_file.clone(),
    }
}

/// `/system/parts` as the Parts tab shows it.
pub fn slot_rows(m: &Parts) -> Vec<SlotRow> {
    m.slots
        .iter()
        .map(|s| SlotRow {
            slot: s.slot.clone(),
            part: s.part.clone(),
            source: source_word(s.source_kind).into(),
            state: state_word(s.state).into(),
            why: s.why.clone(),
            swapped_by: s.swapped_by.clone(),
            swapped_at: f64::from(s.swapped_at.sec) + f64::from(s.swapped_at.nanosec) * 1e-9,
            allowed: s.allowed.clone(),
        })
        .collect()
}

/// `/system/algorithms` as the Parts tab shows it: (job, what does it).
pub fn algorithm_rows(m: &DiagnosticStatus) -> Vec<(String, String)> {
    m.values
        .iter()
        .map(|v| (v.key.clone(), v.value.clone()))
        .collect()
}

/// `/system/parts` as the car picker hears it (a fake part outlines the car).
pub fn world_parts(m: &Parts) -> Vec<Part> {
    m.slots
        .iter()
        .map(|s| Part {
            slot: s.slot.clone(),
            part: s.part.clone(),
            source: s.source_kind,
        })
        .collect()
}

/// The car picker, shared with the server and the other domains' threads.
pub type SharedCars = Arc<Mutex<Cars>>;

/// Hears a `/system/car` into the picker; a refusal said once.
pub fn hear_car(cars: &SharedCars, domain: u8, m: &CarInfo) {
    let mut c = cars.lock().unwrap_or_else(|p| p.into_inner());
    if let Err(Some(why)) = c.hear_car(domain, announcement(m), std::time::Instant::now()) {
        eprintln!("aav_web: /system/car on domain {domain} not listed: {why}");
    }
}

/// Starts the thread. `swaps`: (slot, part) to ask the keeper for, only with `--parts`.
/// `cars`: the picker, told about the page's own car.
pub fn start(
    parts: bool,
    shared: News,
    swaps: Receiver<(String, String)>,
    cars: SharedCars,
    stop: Arc<AtomicBool>,
) -> Result<JoinHandle<()>> {
    // No command-line arguments: the launch's remaps (__node:=web) are the other node's.
    let context = Context::new(Vec::<String>::new(), InitOptions::new())?;
    let mut executor = context.create_basic_executor();
    let node = executor.create_node("web_parts")?;
    let latched = |topic: &'static str| topic.keep_last(1).reliable().transient_local();
    let own = cars.lock().unwrap_or_else(|p| p.into_inner()).own();
    let n = Arc::clone(&shared);
    let c = Arc::clone(&cars);
    let car = node.create_subscription(latched("/system/car"), move |m: CarInfo| {
        hear_car(&c, own, &m);
        news(&n).car = Some((m.name, m.kind));
    })?;
    let n = Arc::clone(&shared);
    let slots = node.create_subscription(latched("/system/parts"), move |m: Parts| {
        cars.lock()
            .unwrap_or_else(|p| p.into_inner())
            .hear_parts(own, world_parts(&m));
        news(&n).slots = Some(slot_rows(&m));
    })?;
    let n = Arc::clone(&shared);
    let algorithms =
        node.create_subscription(latched("/system/algorithms"), move |m: DiagnosticStatus| {
            news(&n).algorithms = algorithm_rows(&m);
        })?;
    let n = Arc::clone(&shared);
    let virtual_line = node.create_subscription(
        latched("/system/virtual_things"),
        move |m: DiagnosticStatus| news(&n).virtual_line = Some(m.message),
    )?;
    let client = if parts {
        Some(node.create_client::<SwapPart>("/system/swap_part")?)
    } else {
        None
    };
    let switch = if parts {
        Some(node.create_client::<SetBool>("/world/virtual/switch")?)
    } else {
        None
    };
    Ok(thread::Builder::new().name("parts".into()).spawn(move || {
        let _keep = (car, slots, algorithms, virtual_line);
        while !stop.load(Ordering::SeqCst) {
            let _ = executor.spin(SpinOptions::default().timeout(SPIN));
            for (slot, part) in swaps.try_iter() {
                if slot == crate::parts::VIRTUAL_SLOT {
                    ask_switch(switch.as_ref(), &part, &shared);
                    continue;
                }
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

/// The Lot's "Virtual people" button: `/world/virtual/switch`, its answer into the news.
fn ask_switch(switch: Option<&Client<SetBool>>, part: &str, shared: &News) {
    let (Some(switch), Some(on)) = (switch, crate::parts::virtual_switch(part)) else {
        return;
    };
    if !switch.service_is_ready().unwrap_or(false) {
        news(shared).virtual_answer =
            Some("no virtual things on this car (virtual_things:=true)".into());
        return;
    }
    let n = Arc::clone(shared);
    let sent = switch.call_then(&SetBool_Request { data: on }, move |r: SetBool_Response| {
        let word = if r.success { "done" } else { "refused" };
        news(&n).virtual_answer = Some(format!("{word}: {}", r.message));
    });
    if let Err(e) = sent {
        news(shared).virtual_answer = Some(format!("the call failed: {e}"));
    }
}
