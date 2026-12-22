//! ghost: place or remove the pretend obstacle from a terminal (`pixi run ghost ...`).
//!
//! ```text
//! pixi run ghost ahead 10        a ghost 10 m in front of the car's bumper
//! pixi run ghost at 20 0         a ghost at map x 20, y 0
//! pixi run ghost size 0.3 1.2    a post instead of a person
//! pixi run ghost off             take it away
//! pixi run ghost --local ...     Ravensim or the bench on this computer (they stay local)
//! ```
//!
//! Subscribes  nothing
//! Publishes   nothing
//! Serves      nothing
//! Calls       /ghost_obstacle/set_parameters_atomically (rcl_interfaces): every value of
//!             one command at once, so the ghost never lands at a half-changed place.
//!             rclrs has no parameter client, so this is a plain service client.
//!
//! The words' meaning is ghost-core's `command`. Exit 0 done, 1 no node or refused,
//! 2 the words weren't a command (the usage is printed).

use std::process::ExitCode;
use std::sync::{Arc, Mutex};
use std::time::Duration;

use anyhow::{bail, Context as _, Result};
use ghost_core::command::{command, Setting, Value};
use rclrs::*;
use ros_env::rcl_interfaces::msg::{Parameter, ParameterType, ParameterValue};
use ros_env::rcl_interfaces::srv::{
    SetParametersAtomically, SetParametersAtomically_Request, SetParametersAtomically_Response,
};

const NODE: &str = "/ghost_obstacle";
const WAIT: Duration = Duration::from_secs(10);

fn main() -> ExitCode {
    // ros2 run passes our words; anything from --ros-args on is rcl's.
    let mut words: Vec<String> = std::env::args()
        .skip(1)
        .take_while(|w| w != "--ros-args")
        .collect();
    if words.first().map(String::as_str) == Some("--local") {
        words.remove(0);
        stay_local();
    }
    let settings = match command(&words) {
        Ok(s) => s,
        Err(usage) => {
            eprintln!("{usage}");
            return ExitCode::from(2);
        }
    };
    match send(&settings) {
        Ok(()) => {
            let said: Vec<String> = settings.iter().map(|(k, v)| format!("{k} {v}")).collect();
            println!("ghost: {}", said.join(", "));
            ExitCode::SUCCESS
        }
        Err(e) => {
            eprintln!("{e:#}");
            ExitCode::from(1)
        }
    }
}

/// Ravensim or the bench on this computer (tools/ros.sh --local, tools/keyboard.sh): pixi
/// has set the car's network already, so override it, before rcl starts.
fn stay_local() {
    let range = std::env::var("AAV_DISCOVERY").unwrap_or_else(|_| "LOCALHOST".into());
    if range == "LOCALHOST" {
        std::env::remove_var("ROS_STATIC_PEERS");
    }
    std::env::set_var("ROS_AUTOMATIC_DISCOVERY_RANGE", range);
}

/// One setting as an rcl_interfaces Parameter.
fn parameter((name, value): &Setting) -> Parameter {
    let mut v = ParameterValue::default();
    match *value {
        Value::Bool(b) => {
            v.type_ = ParameterType::PARAMETER_BOOL;
            v.bool_value = b;
        }
        Value::Number(n) => {
            v.type_ = ParameterType::PARAMETER_DOUBLE;
            v.double_value = n;
        }
    }
    Parameter {
        name: (*name).to_string(),
        value: v,
    }
}

/// Set every value at once; an error says why it didn't happen.
fn send(settings: &[Setting]) -> Result<()> {
    let context = Context::default_from_env()?;
    let mut executor = context.create_basic_executor();
    let node = executor.create_node("ghost_cli")?;
    let client = node.create_client::<SetParametersAtomically>(
        format!("{NODE}/set_parameters_atomically").as_str(),
    )?;
    let ready = client.notify_on_service_ready();
    // A timeout ends the spin with an error; whether the service is up is what counts.
    let _ = executor.spin(
        SpinOptions::default()
            .until_promise_resolved(ready)
            .timeout(WAIT),
    );
    if !client.service_is_ready().unwrap_or(false) {
        bail!("No {NODE}: start Ravensim or the car with ghost:=true");
    }
    let request = SetParametersAtomically_Request {
        parameters: settings.iter().map(parameter).collect(),
    };
    let answer: Arc<Mutex<Option<SetParametersAtomically_Response>>> = Arc::default();
    let slot = Arc::clone(&answer);
    let done = client
        .call_then(&request, move |r: SetParametersAtomically_Response| {
            *slot
                .lock()
                .unwrap_or_else(std::sync::PoisonError::into_inner) = Some(r);
        })
        .with_context(|| format!("{NODE}/set_parameters_atomically"))?;
    let _ = executor.spin(
        SpinOptions::default()
            .until_promise_resolved(done)
            .timeout(WAIT),
    );
    let reply = answer
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner)
        .take();
    match reply {
        None => bail!("{NODE} refused: no answer in {} s", WAIT.as_secs()),
        Some(r) if !r.result.successful => bail!("{NODE} refused: {}", r.result.reason),
        Some(_) => Ok(()),
    }
}
