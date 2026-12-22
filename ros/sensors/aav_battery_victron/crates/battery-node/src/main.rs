//! battery_monitor: the Victron battery monitor (VE.Direct over serial) as ROS topics, in
//! Rust. The Python node's port (2024-25 team, `Battery-Monitor-ROS`; PROVENANCE.md),
//! with its two node names, parameters, topics and fields.
//!
//! Node battery_state_publisher
//!   Publishes   /vehicle/battery            sensor_msgs/BatteryState  frame base_link
//!   Parameters  port (/dev/aav/battery), baud (19200; 0 leaves the speed alone, for a
//!               pseudo-terminal in a test)
//! Node heartbeat_publisher
//!   Publishes   /vehicle/battery/heartbeat  std_msgs/String  "Current Time: <ctime>"
//!
//! Both publish once per good block that brings a reading (V, I, SOC or VS), once all four
//! are known (`vedirect`). QoS: the default (reliable, depth 10), as the Python's.
//!
//! Where it differs from the Python, on purpose:
//! - the nodes spin, so `ros2 param` answers;
//! - a field that isn't a whole number drops that reading with a warning (the Python
//!   crashed);
//! - it exits with an error when the port goes away, so a launch `respawn` can bring it
//!   back.
//!
//! Watching itself (aav_watch): parameters watch, trace, trace_dir, all off by default;
//! watch:=true also publishes system/battery_state_publisher/health (DiagnosticArray, 1 Hz).

use std::{
    io::ErrorKind,
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc,
    },
    thread,
    time::Duration,
};

use anyhow::{bail, Context as _, Result};
use rclrs::*;
use ros_env::sensor_msgs::msg::BatteryState;
use ros_env::std_msgs::msg::String as StringMsg;
use vedirect::{heartbeat_text, Event, Parser, Reading};
use watch_rclrs::Watch;

/// How long a read waits before checking whether the node is stopping.
const READ_TIMEOUT: Duration = Duration::from_millis(100);

/// The publishers.
struct Output {
    battery: Publisher<BatteryState>,
    heartbeat: Publisher<StringMsg>,
    /// aav_watch: counts each reading sent (watch:=true).
    watch: Watch,
}

/// The message, field by field as the Python's `createBatteryState`.
fn battery_state(r: &Reading, node: &Node) -> BatteryState {
    let mut msg = BatteryState::default();
    msg.header.stamp = node.get_clock().now().to_ros_msg().unwrap_or_default();
    msg.header.frame_id = "base_link".into();
    msg.voltage = r.voltage;
    msg.temperature = f32::NAN;
    msg.current = r.current;
    msg.charge = f32::NAN;
    msg.capacity = f32::NAN;
    msg.design_capacity = f32::NAN;
    msg.percentage = r.percentage;
    msg.power_supply_status = BatteryState::POWER_SUPPLY_STATUS_UNKNOWN;
    msg.power_supply_health = BatteryState::POWER_SUPPLY_HEALTH_UNKNOWN;
    msg.power_supply_technology = BatteryState::POWER_SUPPLY_TECHNOLOGY_UNKNOWN;
    msg.present = true;
    // [0] the pack, [1] the 12 V regulator.
    msg.cell_voltage = vec![r.voltage, r.regulator_voltage];
    msg.cell_temperature = vec![f32::NAN, f32::NAN];
    msg.location = "Battery Pack".into();
    msg.serial_number = "BW12500".into();
    msg
}

fn main() -> Result<()> {
    let context = Context::default_from_env()?;
    let mut executor = context.create_basic_executor();
    let node = executor.create_node("battery_state_publisher")?;
    let heart = executor.create_node("heartbeat_publisher")?;

    // Kept alive as long as the node: rclrs undeclares a parameter when it is dropped.
    let port_param: ReadOnlyParameter<Arc<str>> = node
        .declare_parameter("port")
        .default("/dev/aav/battery".into()) // the udev name
        .read_only()?;
    let baud_param: ReadOnlyParameter<i64> =
        node.declare_parameter("baud").default(19_200).read_only()?;
    let (port, baud) = (port_param.get(), baud_param.get());
    let baud = u32::try_from(baud).with_context(|| format!("baud {baud} is not a baud rate"))?;
    let mut serial = serialport::new(&*port, baud)
        .timeout(READ_TIMEOUT)
        .open()
        .with_context(|| format!("Failed to open: {port}"))?;
    log_info!(node.logger(), "Opened {port} at {baud} baud");

    let out = Output {
        battery: node.create_publisher("/vehicle/battery")?,
        heartbeat: heart.create_publisher("/vehicle/battery/heartbeat")?,
        watch: Watch::new(&node)?,
    };

    // Ctrl-C, or launch stopping us: halt the executor, and the reader stops with it.
    let running = Arc::new(AtomicBool::new(true));
    let commands = Arc::clone(executor.commands());
    {
        let running = Arc::clone(&running);
        let commands = Arc::clone(&commands);
        ctrlc::set_handler(move || {
            running.store(false, Ordering::SeqCst);
            commands.halt_spinning();
        })?;
    }

    let reader = {
        let node = Arc::clone(&node);
        let running = Arc::clone(&running);
        thread::spawn(move || {
            let result = read_loop(&node, serial.as_mut(), &out, &running);
            if let Err(e) = &result {
                log_error!(node.logger(), "{e:#}");
            }
            running.store(false, Ordering::SeqCst);
            commands.halt_spinning();
            result
        })
    };

    executor.spin(SpinOptions::default()).first_error()?;
    running.store(false, Ordering::SeqCst);
    match reader.join() {
        Ok(result) => result,
        Err(_) => bail!("the reader thread panicked"),
    }
}

/// Reads the port until the node stops or the port fails; publishes each reading.
fn read_loop(
    node: &Node,
    serial: &mut dyn serialport::SerialPort,
    out: &Output,
    running: &AtomicBool,
) -> Result<()> {
    let mut parser = Parser::default();
    let mut buf = [0u8; 256];
    while running.load(Ordering::SeqCst) {
        let n = match serial.read(&mut buf) {
            Ok(0) => bail!("the battery monitor's port closed"),
            Ok(n) => n,
            Err(e) if matches!(e.kind(), ErrorKind::TimedOut | ErrorKind::Interrupted) => continue,
            Err(e) => return Err(e).context("reading the battery monitor's port"),
        };
        for &byte in &buf[..n] {
            match parser.push(byte) {
                Some(Event::Block(_)) => match parser.reading() {
                    Some(Ok(reading)) => {
                        out.battery.publish(battery_state(&reading, node))?;
                        out.watch.published("/vehicle/battery");
                        let ctime = chrono::Local::now().format("%a %b %e %H:%M:%S %Y");
                        out.heartbeat.publish(StringMsg {
                            data: heartbeat_text(&ctime.to_string()),
                        })?;
                    }
                    Some(Err(e)) => log_warn!(node.logger(), "dropped a reading: {e}"),
                    None => {}
                },
                Some(Event::BadChecksum) => log_warn!(
                    node.logger().throttle(Duration::from_secs(1)),
                    "bad checksum, discarding block"
                ),
                None => {}
            }
        }
    }
    Ok(())
}
