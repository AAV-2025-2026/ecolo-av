//! nav_group: the navigation nodes in one program (TODO 23,
//! `docs/designs/2026-12-14_navigation-group.md`; navigation.launch.py `nav_group:=true`).
//!
//! `nav_group [--nodes costmap,planner,navigator,velocity_smoother,mpc] --ros-args ...`
//!
//! Each part is the node its own program starts, built by that program's own library
//! (`costmap_node::run`, `planner_node::run`...): the same node name, parameters, topics,
//! services and actions, so nothing downstream can tell. Each runs on its own thread with
//! its own executor, so a slow plan never makes the follower's tick late. The parts still
//! talk over ROS (DDS within one process); nothing is handed over in memory yet (the
//! design's step 5, only if measured).
//!
//! Subscribes, publishes, serves and calls: what each part does alone (its `main.rs`).
//! Parameters: each part its own, by node name, from the launch's one file (one block
//! per node: navigation.launch.py writes it). Remappings by node name
//! (`-r velocity_smoother:cmd_vel:=cmd_vel_nav`).
//!
//! If one part stops (an error), the others are halted and the program exits with that
//! error, so launch's respawn starts the whole group again. Ctrl-C halts every part.
//!
//! Watching itself (aav_watch): parameters watch, trace, trace_dir, all off by default;
//! watch:=true also publishes system/costmap/health, system/planner/health, system/navigator/health, system/velocity_smoother/health, system/mpc/health (DiagnosticArray, 1 Hz).

use std::sync::{mpsc, Arc};
use std::thread;

use anyhow::{anyhow, Context as _, Result};
use nav_group_core::{Part, Parts};
use rclrs::{Context, CreateBasicExecutor, Executor};

/// Runs one part on `executor` until it is halted.
fn run(part: Part, executor: &mut Executor) -> Result<()> {
    match part {
        Part::Costmap => costmap_node::run(executor),
        Part::Planner => planner_node::run(executor),
        Part::Navigator => navigator_node::run(executor),
        Part::Smoother => smoother_node::run(executor),
        Part::Mpc => mpc_node::run(executor),
    }
}

fn main() -> Result<()> {
    let parts = Parts::from_args(std::env::args().skip(1))?;
    let context = Context::default_from_env()?;
    let (halts_tx, halts_rx) = mpsc::channel();
    let (done_tx, done_rx) = mpsc::channel::<(Part, Result<()>)>();
    let mut threads = Vec::new();
    for part in parts.iter() {
        let (context, halts, done) = (context.clone(), halts_tx.clone(), done_tx.clone());
        threads.push(
            thread::Builder::new()
                .name(part.node_name().into())
                .spawn(move || {
                    let mut executor = context.create_basic_executor();
                    // The receiver lives until every part has sent its own.
                    let _ = halts.send(Arc::clone(executor.commands()));
                    let _ = done.send((part, run(part, &mut executor)));
                })
                .with_context(|| format!("starting {part}'s thread"))?,
        );
    }
    drop((halts_tx, done_tx));
    let halts: Vec<_> = halts_rx.iter().collect();
    let halt_all = {
        let halts = halts.clone();
        move || halts.iter().for_each(|h| h.halt_spinning())
    };
    // Ctrl-C, or launch stopping us: every part stops spinning, and the program exits.
    ctrlc::set_handler(halt_all.clone())?;
    // The first part to stop, for whatever reason, stops the rest.
    let first = done_rx
        .recv()
        .map_err(|_| anyhow!("every part's thread ended without a word"))?;
    halt_all();
    let mut outcome = first.1.with_context(|| format!("{}", first.0));
    for (part, result) in done_rx.iter() {
        if let (Ok(()), Err(e)) = (&outcome, result) {
            outcome = Err(e.context(part.node_name()));
        }
    }
    for t in threads {
        t.join().map_err(|_| anyhow!("a part's thread panicked"))?;
    }
    outcome
}
