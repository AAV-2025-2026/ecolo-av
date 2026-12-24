//! estop_keeper: the one owner of the e-stop (the audit, 23 Dec, row 1.3). A press
//! latches it; only a person's clear lets go; it is said ten times a second, so a node
//! that restarts hears it again, and silence means stopped (twist_mux's estop_state lock).
//!
//! Subscribes  /safety/estop            std_msgs/Bool: true = a press (every e-stop button
//!                                      as before); false is ignored, logged
//! Publishes   /safety/estop/state      std_msgs/Bool, at rate_hz and on each change: true
//!                                      while pressed. twist_mux's estop_state lock (255,
//!                                      0.5 s: silence locks), ego and the bridges
//! Serves      /safety/estop/clear      std_srvs/Trigger: a person clears it (pixi run
//!                                      clear estop); refused within still_pressed s of a
//!                                      press
//! Parameters  rate_hz (10), still_pressed (s, 1.0), state_file ('' = not kept: a restart
//!             starts clear; the real car sets one, so a restart remembers a press). The
//!             rule is safety-core's estop module.
//!
//! Times come from the steady clock.

use std::any::Any;
use std::path::PathBuf;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use anyhow::{bail, Result};
use rclrs::*;
use ros_env::std_msgs::msg::Bool;
use ros_env::std_srvs::srv::{Trigger, Trigger_Request, Trigger_Response};
use safety_core::estop::{Estop, Heard};
use safety_node::{lock, run, Params};

struct Keeper {
    estop: Estop,
    start: Instant,
    file: Option<PathBuf>,
    logger: Logger,
    out: Publisher<Bool>,
}

impl Keeper {
    fn now(&self) -> f64 {
        self.start.elapsed().as_secs_f64()
    }

    fn say(&self) {
        if let Err(e) = self.out.publish(Bool {
            data: self.estop.pressed(),
        }) {
            log_warn!(
                self.logger.throttle(Duration::from_secs(2)),
                "/safety/estop/state: {e}"
            );
        }
    }

    fn save(&self) {
        let Some(file) = &self.file else {
            return;
        };
        if let Some(dir) = file.parent() {
            let _ = std::fs::create_dir_all(dir);
        }
        if let Err(e) = std::fs::write(file, self.estop.saved()) {
            log_error!(&self.logger, "{}: {e}", file.display());
        }
    }

    fn heard(&mut self, data: bool) {
        let was = self.estop.pressed();
        let now = self.now();
        match self.estop.heard(now, data) {
            Heard::Pressed => {
                if !was {
                    log_warn!(
                        &self.logger,
                        "E-STOP pressed: held until a person clears it"
                    );
                    self.save();
                    self.say();
                }
            }
            Heard::IgnoredFalse => log_warn!(
                self.logger.throttle(Duration::from_secs(5)),
                "a false on /safety/estop: ignored (a person clears it: pixi run clear estop)"
            ),
        }
    }

    fn clear(&mut self) -> Trigger_Response {
        let now = self.now();
        match self.estop.clear(now) {
            Ok(()) => {
                log_warn!(&self.logger, "e-stop cleared by a person");
                self.save();
                self.say();
                Trigger_Response {
                    success: true,
                    message: "e-stop cleared".into(),
                }
            }
            Err(why) => {
                log_error!(&self.logger, "clear refused: {why}");
                Trigger_Response {
                    success: false,
                    message: why.to_string(),
                }
            }
        }
    }
}

fn start(node: &Node) -> Result<Vec<Box<dyn Any>>> {
    let mut p = Params::new(node);
    let rate = p.number("rate_hz", 10.0)?;
    if rate.is_nan() || rate <= 0.0 {
        bail!("rate_hz:={rate}: a rate must be above 0 Hz");
    }
    let still_pressed = p.number("still_pressed", 1.0)?;
    let state_file = p.text("state_file", "")?;
    let mut keep = p.into_keep();
    let file = (!state_file.is_empty()).then(|| {
        let path = match state_file.strip_prefix("~/") {
            Some(rest) => std::env::var_os("HOME").map_or_else(
                || PathBuf::from(&state_file),
                |home| PathBuf::from(home).join(rest),
            ),
            None => PathBuf::from(&state_file),
        };
        path
    });
    let mut estop = Estop::new(still_pressed);
    let logger = node.logger().clone();
    if let Some(file) = &file {
        if let Ok(text) = std::fs::read_to_string(file) {
            estop.restore(&text);
            if estop.pressed() {
                log_warn!(
                    &logger,
                    "the e-stop was pressed before this restart ({}): still held",
                    file.display()
                );
            }
        }
    }
    let me = Arc::new(Mutex::new(Keeper {
        estop,
        start: Instant::now(),
        file,
        logger,
        out: node.create_publisher("/safety/estop/state")?,
    }));
    let m = Arc::clone(&me);
    keep.push(Box::new(
        node.create_subscription("/safety/estop", move |msg: Bool| lock(&m).heard(msg.data))?,
    ));
    let m = Arc::clone(&me);
    keep.push(Box::new(node.create_service::<Trigger, _>(
        "/safety/estop/clear",
        move |_: Trigger_Request| lock(&m).clear(),
    )?));
    let m = Arc::clone(&me);
    keep.push(Box::new(node.create_timer_repeating(
        Duration::from_secs_f64(1.0 / rate).node_time(),
        move || lock(&m).say(),
    )?));
    keep.push(Box::new(me));
    Ok(keep)
}

fn main() -> Result<()> {
    run("estop_keeper", start)
}
