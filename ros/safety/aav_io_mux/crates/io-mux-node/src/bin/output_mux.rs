//! output_mux in Rust: passes ego's commands to one target, only while every source is
//! that target's. A drop-in for aav_io_mux's output_mux.py: the same node name, topics,
//! QoS, parameters, service and answers. The logic is `io-mux-core`, with no ROS.
//! **A safety lock** (it makes the heartbeat the ESP32 brakes without): the default since
//! Ben, 17 Nov; the Python one was removed on 22 Nov.
//!
//! Subscribes  ego/actuator_cmd          ackermann_msgs/AckermannDriveStamped (ego, 50 Hz)
//!             system/sensor_mux/state   aav_interfaces/SourceCheck (the sensor mux, 2 Hz)
//!             system/source             aav_interfaces/DataSource (reliable, transient
//!                                       local, depth 50)
//!             hud/<screen>/heartbeat    std_msgs/UInt64: only for each of `screens`
//!             safety/stands             std_msgs/Bool: the stands interlock's heartbeat
//!                                       (10 Hz), only with target stands
//! Publishes   control/<target>/actuator_cmd  ackermann_msgs/AckermannDriveStamped: ego's
//!                                       command, unchanged, while the gate is open
//!             control/<target>/heartbeat  aav_interfaces/Heartbeat: one for each command
//!                                       passed on, counter +1 (a byte), so it moves only
//!                                       while OPEN. The Motor Pi relays it to the ESP32
//!             safety/output_mux/state   std_msgs/String, 2 Hz and on each change: OPEN,
//!                                       WAIT or STOP, the target, and why
//! Serves      safety/output_mux/clear   std_srvs/Trigger: a person reopens a latched stop
//!
//! Parameters  target (car; sim, turtle, bench or stands), settle (2.0 s),
//!             stale_after (3.0 s), screens (comma-separated names, empty: none; refused
//!             for car and stands), stands_topics (comma-separated: where STANDS counts,
//!             target stands only; empty: nowhere), stands_publisher (the one node trusted
//!             on /safety/stands; empty: none, so target stands waits for ever),
//!             command_publisher ('' = not checked; io_mux.launch.py: ego): the one node
//!             that may publish ego/actuator_cmd; any other latches STOP (24 Dec),
//!             state_file ('' = not kept; `~/` is the home folder): the latch's reasons,
//!             one a line, so a STOP latched before a restart is still latched after it
//!             until a person clears it (the audit's 1.15; the car's:
//!             ~/.local/state/aav/output-mux-latch)
//!
//! target stands is the real car on its stands (the digital twin, step 6): its commands
//! go to /control/car/actuator_cmd, and it needs the interlock's heartbeat from
//! `stands_publisher` alone, under 0.3 s old (`provenance::Gate::with_stands`).
//!
//! The gate (`provenance::Gate`) opens once the sensor mux says ok for the target's
//! source, nothing on /system/source says otherwise, and both have held for `settle` s.
//! Evidence latches a stop until a person clears it; doubt only holds it shut. Its clock
//! is a steady one, not simulated time. A ROS graph that can't be read skips that
//! re-judging (the report then ages, and the gate waits). Stops cleanly on SIGINT,
//! SIGTERM or SIGHUP.

use std::any::Any;
use std::collections::HashSet;
use std::path::PathBuf;
use std::sync::Arc;
use std::time::Duration;

use anyhow::Result;
use io_mux_core::latch;
use io_mux_core::muxes::{screen_names, topic_names, Level, OutputMux, Published};
use io_mux_core::provenance::{kinds_name, Kind, COMMAND_TOPIC, STANDS_TOPIC};
use io_mux_node::{
    announcers_alive, entries_of, publishers_of, steady_now, Declarer, SOURCE_DEPTH,
};
use rclrs::*;
use ros_env::aav_interfaces::msg::{DataSource, Heartbeat, SourceCheck};
use ros_env::ackermann_msgs::msg::AckermannDriveStamped;
use ros_env::std_msgs::msg::{Bool, String as Text, UInt64};
use ros_env::std_srvs::srv::{Trigger, Trigger_Request, Trigger_Response};

struct State {
    mux: OutputMux,
    node: Node,
    out: Publisher<AckermannDriveStamped>,
    heartbeat: Publisher<Heartbeat>,
    state: Publisher<Text>,
    logger: Logger,
    /// Whether the target takes STANDS, so the interlock's publishers are read.
    stands: bool,
    /// Where the latch is kept across a restart (`state_file`), if anywhere.
    file: Option<PathBuf>,
    /// The latch as last written there.
    kept: Vec<String>,
    /// Whether the graph's publishers of ego's commands are read (`command_publisher`).
    checks_commands: bool,
}

fn main() -> Result<()> {
    let context = Context::default_from_env()?;
    let mut executor = context.create_basic_executor();
    let node = executor.create_node("output_mux")?;
    let _running = start(&node)?;
    let commands = Arc::clone(executor.commands());
    ctrlc::set_handler(move || commands.halt_spinning())?;
    executor.spin(SpinOptions::default()).first_error()?;
    Ok(())
}

fn start(node: &Node) -> Result<Vec<Box<dyn Any>>> {
    let mut d = Declarer::new(node);
    let target = d.text("target", "car")?;
    let settle = d.number("settle", 2.0)?;
    let stale_after = d.number("stale_after", 3.0)?;
    let screens = screen_names(&d.text("screens", "")?);
    let stands_topics = topic_names(&d.text("stands_topics", "")?);
    let stands_publisher = d.text("stands_publisher", "")?;
    let state_file = d.text("state_file", "")?;
    let command_publisher = d.text("command_publisher", "")?;
    let mut mux = OutputMux::new(&target, settle, stale_after, screens)?
        .with_stands(stands_topics, &stands_publisher)
        .with_command_publisher(&command_publisher);
    let file = home_path(&state_file);
    let mut kept = Vec::new();
    if let Some(file) = &file {
        if let Ok(text) = std::fs::read_to_string(file) {
            kept = latch::restored(&text);
            if !kept.is_empty() {
                log_warn!(
                    node.logger(),
                    "latched before this restart ({}): still STOP until a person clears it",
                    file.display()
                );
            }
            mux.restore_latch(kept.clone());
        }
    }
    let gate = mux.gate();
    let stands = gate.accepted.contains(&Kind::Stands);
    let (topic, beat_topic, expected) = (
        gate.target.command_topic(),
        gate.target.heartbeat_topic(),
        kinds_name(gate.accepted),
    );
    let screens = gate.screens.clone();
    let logger = node.logger().clone();
    let worker = node.create_worker(State {
        mux,
        node: node.clone(),
        out: node.create_publisher(topic.as_str().keep_last(10))?,
        heartbeat: node.create_publisher(beat_topic.as_str().keep_last(10))?,
        state: node.create_publisher("safety/output_mux/state".keep_last(10))?,
        logger: logger.clone(),
        stands,
        file,
        kept,
        checks_commands: !command_publisher.trim().is_empty(),
    });
    let mut keep: Vec<Box<dyn Any>> = vec![
        Box::new(worker.create_subscription(
            "ego/actuator_cmd".keep_last(10),
            |s: &mut State, msg: AckermannDriveStamped| s.on_cmd(msg),
        )?),
        Box::new(worker.create_subscription(
            "system/sensor_mux/state".keep_last(10),
            |s: &mut State, msg: SourceCheck| s.on_check(msg),
        )?),
        Box::new(
            worker.create_subscription(
                "system/source"
                    .keep_last(SOURCE_DEPTH)
                    .reliable()
                    .transient_local(),
                |s: &mut State, msg: DataSource| s.on_source(&msg),
            )?,
        ),
        Box::new(worker.create_service::<Trigger, _>(
            "safety/output_mux/clear",
            |s: &mut State, _: Trigger_Request| s.on_clear(),
        )?),
        // Little work beside the commands, so a command never waits long behind it: the
        // graph (who still announces) twice a second, and the state with it.
        Box::new(worker.create_timer_repeating(
            Duration::from_secs_f64(0.5).steady_time(),
            |s: &mut State| s.on_timer(),
        )?),
    ];
    if stands {
        keep.push(Box::new(worker.create_subscription(
            "safety/stands".keep_last(10),
            |s: &mut State, msg: Bool| s.on_stands(msg.data),
        )?));
    }
    for screen in screens {
        let topic = format!("hud/{screen}/heartbeat");
        keep.push(Box::new(worker.create_subscription(
            topic.as_str().keep_last(10),
            move |s: &mut State, _: UInt64| s.mux.beat(&screen, steady_now()),
        )?));
    }
    keep.push(Box::new(worker));
    keep.extend(d.finish());
    log_info!(
        &logger,
        "target:={target}: ego/actuator_cmd -> {topic}, while every source is {expected}"
    );
    Ok(keep)
}

impl State {
    fn alive(&self) -> Option<HashSet<String>> {
        match announcers_alive(&self.node) {
            Ok(alive) => Some(alive),
            Err(e) => {
                log_error!(&self.logger, "{e:#}: not judged this time");
                None
            }
        }
    }

    fn on_cmd(&mut self, msg: AckermannDriveStamped) {
        let Some(counter) = self.mux.command(steady_now()) else {
            return;
        };
        let header = msg.header.clone();
        if let Err(e) = self.out.publish(msg) {
            log_error!(&self.logger, "the command: {e}");
        }
        if let Err(e) = self.heartbeat.publish(Heartbeat { header, counter }) {
            log_error!(&self.logger, "the heartbeat: {e}");
        }
    }

    fn on_check(&mut self, msg: SourceCheck) {
        let Some(alive) = self.alive() else { return };
        let said = self.mux.check(
            steady_now(),
            &alive,
            Kind::from_byte(msg.source),
            msg.ok,
            msg.problems,
            msg.doubts,
        );
        self.say(said);
    }

    fn on_source(&mut self, msg: &DataSource) {
        let Some(alive) = self.alive() else { return };
        let said = self
            .mux
            .source(steady_now(), &alive, &msg.announcer, entries_of(msg));
        self.say(said);
    }

    /// The nodes publishing /safety/stands now; `None` (and logged) if the graph can't
    /// be read.
    fn stands_publishers(&self) -> Option<Vec<String>> {
        match publishers_of(&self.node, STANDS_TOPIC) {
            Ok(names) => Some(names),
            Err(e) => {
                log_error!(&self.logger, "{e:#}: not judged this time");
                None
            }
        }
    }

    fn on_stands(&mut self, value: bool) {
        let Some(alive) = self.alive() else { return };
        let Some(publishers) = self.stands_publishers() else {
            return;
        };
        let said = self.mux.stands(steady_now(), &alive, &publishers, value);
        self.say(said);
    }

    fn on_timer(&mut self) {
        let Some(alive) = self.alive() else { return };
        if self.stands {
            let Some(publishers) = self.stands_publishers() else {
                return;
            };
            self.mux.stands_graph(&publishers);
        }
        if self.checks_commands {
            match publishers_of(&self.node, COMMAND_TOPIC) {
                Ok(names) => self.mux.command_graph(&names),
                Err(e) => {
                    log_error!(&self.logger, "{e:#}: not judged this time");
                    return;
                }
            }
        }
        let said = self.mux.timer(steady_now(), &alive);
        self.say(Some(said));
    }

    fn on_clear(&mut self) -> Trigger_Response {
        // Without the graph, every announcer would look gone: refuse instead.
        let Some(alive) = self.alive() else {
            return Trigger_Response {
                success: false,
                message: "the ROS graph can't be read now: nothing cleared, try again".into(),
            };
        };
        let (cleared, said) = self.mux.clear(steady_now(), &alive);
        let response = match cleared {
            Ok(message) => {
                log_warn!(&self.logger, "clear: {message}");
                Trigger_Response {
                    success: true,
                    message,
                }
            }
            Err(message) => {
                log_error!(&self.logger, "clear: {message}");
                Trigger_Response {
                    success: false,
                    message,
                }
            }
        };
        self.say(said);
        response
    }

    /// Write the latch to `state_file` when it changed: its reasons, or no file once clear.
    fn keep_latch(&mut self) {
        let Some(file) = &self.file else { return };
        if self.mux.latched() == self.kept.as_slice() {
            return;
        }
        let written = match latch::saved(self.mux.latched()) {
            Some(text) => {
                if let Some(dir) = file.parent() {
                    let _ = std::fs::create_dir_all(dir);
                }
                std::fs::write(file, text)
            }
            None => match std::fs::remove_file(file) {
                Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok(()),
                other => other,
            },
        };
        match written {
            Ok(()) => self.kept = self.mux.latched().to_vec(),
            Err(e) => log_error!(&self.logger, "{}: {e}", file.display()),
        }
    }

    /// Publish the state line, and log a change; keep the latch's file in step.
    fn say(&mut self, said: Option<Published>) {
        self.keep_latch();
        let Some(Published { line, log }) = said else {
            return;
        };
        if let Some(log) = log {
            match log.level {
                Level::Error => log_error!(&self.logger, "{}", log.text),
                Level::Warning => log_warn!(&self.logger, "{}", log.text),
                Level::Info => log_info!(&self.logger, "{}", log.text),
            }
        }
        if let Err(e) = self.state.publish(Text { data: line }) {
            log_error!(&self.logger, "safety/output_mux/state: {e}");
        }
    }
}

/// `state_file` as a path: `~/` is the home folder; empty is none.
fn home_path(text: &str) -> Option<PathBuf> {
    if text.is_empty() {
        return None;
    }
    Some(match (text.strip_prefix("~/"), std::env::var_os("HOME")) {
        (Some(rest), Some(home)) => PathBuf::from(home).join(rest),
        _ => PathBuf::from(text),
    })
}
