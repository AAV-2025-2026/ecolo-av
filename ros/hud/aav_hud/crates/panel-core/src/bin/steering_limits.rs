//! steering_limits: the steering actuator's limits from its marked ends and centre, on the
//! command line. Replaced `aav_legacy_py`'s Python command on 17 Dec (tag
//! `save/legacy-py-2026-12-17`); the rules are panel-core's `steering_limits`, the
//! hardware panel's own.
//!
//!   ros2 run aav_hud steering_limits --left 3420 --centre 1890 --right 480 \
//!       --left-deg 31 --right-deg 29

use std::process::ExitCode;

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let (out, code) = panel_core::steering_limits::command_line(&args);
    println!("{out}");
    ExitCode::from(u8::try_from(code).unwrap_or(1))
}
