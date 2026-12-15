//! Step 0 of the peer-to-peer world (`docs/designs/2026-12-14_p2p-world.md`, DQ1, DQ2):
//! can peers find each other on the world domain with Cyclone DDS, the static peers set
//! for that one context?
//!
//! ```text
//! tools/ros.sh cargo run --release --manifest-path ros/view/aav_world/Cargo.toml \
//!     -p world-ros --example dq1 -- SECONDS NAME RANGE [PEER...]
//!   RANGE: LOCALHOST (this computer only; no peers) or SUBNET (multicast, plus PEERs)
//!   e.g. on laptop A:  ... -- 30 a SUBNET laptop-b.local
//!        on laptop B:  ... -- 30 b SUBNET laptop-a.local
//! ```
//!
//! Opens ONE context on domain 101 through `world_ros::open_context` and the world's
//! plan (`Plan::world_on`), the way `world_link` does; publishes an empty `WorldBodies` as
//! peer `probe/NAME` at 20 Hz and prints, every second, each peer heard, how many
//! messages, and how late on average (wall clock: both computers need chrony). Also prints
//! `ROS_STATIC_PEERS` as the context saw it, and the shell's afterwards (unchanged).
//! `DQ1_DOMAIN` moves it off 101 (a test).

use std::{
    collections::BTreeMap,
    sync::{Arc, Mutex, PoisonError},
    time::{Duration, Instant, SystemTime, UNIX_EPOCH},
};

use rclrs::*;
use ros_env::aav_interfaces::msg::WorldBodies;
use ros_env::builtin_interfaces::msg::Time;
use world_core::guard::{Discovery, Plan};

fn wall() -> f64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0.0, |d| d.as_secs_f64())
}

fn stamp(t: f64) -> Time {
    Time {
        sec: t.floor() as i32,
        nanosec: ((t - t.floor()) * 1e9) as u32,
    }
}

fn main() -> Result<(), String> {
    let mut args = std::env::args().skip(1);
    let usage = "usage: dq1 SECONDS NAME LOCALHOST|SUBNET [PEER...]";
    let seconds: u64 = args.next().and_then(|s| s.parse().ok()).ok_or(usage)?;
    let name = args.next().ok_or(usage)?;
    let discovery = match args.next().as_deref() {
        Some("LOCALHOST") => Discovery::Localhost,
        Some("SUBNET") => Discovery::Subnet,
        _ => return Err(usage.into()),
    };
    let peers: Vec<String> = args.collect();
    let domain = std::env::var("DQ1_DOMAIN")
        .ok()
        .and_then(|d| d.parse().ok())
        .unwrap_or(world_core::cars::WORLD_DOMAIN);
    let plan = Plan::world_on(domain, discovery, peers);
    plan.check().map_err(|e| e.to_string())?;
    println!(
        "domain {domain}: {} static peers {:?} (the shell's: {:?})",
        discovery.env_value(),
        world_ros::static_peers(&plan),
        std::env::var("ROS_STATIC_PEERS").ok()
    );
    let context = world_ros::open_context(&plan).map_err(|e| e.to_string())?;
    println!(
        "after the context: the shell's ROS_STATIC_PEERS {:?}",
        std::env::var("ROS_STATIC_PEERS").ok()
    );
    let mut executor = context.create_basic_executor();
    let node = world_ros::plan_node(&executor, &plan, &format!("dq1_{name}"))
        .map_err(|e| e.to_string())?;
    let me = format!("probe/{name}");
    let heard: Arc<Mutex<BTreeMap<String, (u32, f64)>>> = Arc::default();
    let qos = "/world/bodies".best_effort().keep_last(64);
    let _sub = node
        .create_subscription(qos, {
            let heard = Arc::clone(&heard);
            let me = me.clone();
            move |m: WorldBodies| {
                if m.peer == me {
                    return;
                }
                let late = wall() - (f64::from(m.stamp.sec) + f64::from(m.stamp.nanosec) * 1e-9);
                let mut h = heard.lock().unwrap_or_else(PoisonError::into_inner);
                let entry = h.entry(m.peer).or_insert((0, 0.0));
                entry.0 += 1;
                entry.1 += late;
            }
        })
        .map_err(|e| e.to_string())?;
    let publisher = node
        .create_publisher::<WorldBodies>("/world/bodies".best_effort().keep_last(1))
        .map_err(|e| e.to_string())?;
    let commands = Arc::clone(executor.commands());
    let spinner = std::thread::spawn(move || {
        let _ = executor.spin(SpinOptions::default());
    });
    println!("pid {} as {me}", std::process::id());
    let end = Instant::now() + Duration::from_secs(seconds);
    let mut seq = 0u32;
    let mut next_print = Instant::now() + Duration::from_secs(1);
    while Instant::now() < end {
        seq += 1;
        let _ = publisher.publish(WorldBodies {
            stamp: stamp(wall()),
            peer: me.clone(),
            seq,
            ..Default::default()
        });
        if Instant::now() >= next_print {
            next_print += Duration::from_secs(1);
            let mut h = heard.lock().unwrap_or_else(PoisonError::into_inner);
            let line: Vec<String> = h
                .iter()
                .map(|(peer, (n, late))| {
                    format!(
                        "{peer}: {n} msgs, {:.1} ms late",
                        late / f64::from(*n) * 1e3
                    )
                })
                .collect();
            println!("heard {}: {}", h.len(), line.join("; "));
            h.clear();
        }
        std::thread::sleep(Duration::from_millis(50));
    }
    commands.halt_spinning();
    let _ = spinner.join();
    Ok(())
}
