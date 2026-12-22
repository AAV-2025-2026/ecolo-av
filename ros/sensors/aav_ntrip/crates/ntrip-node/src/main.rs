//! ntrip_client, in Rust: RTK corrections from an NTRIP caster, for an RTK GPS receiver.
//!
//! Off by default: sensors.launch.py starts it only with rtk:=true. The NEO-M9N on the car
//! since 3 Dec can't use them for centimetres (single band, no RTK); see the README.
//!
//! Subscribes  sensors/gps/fix    sensor_msgs/NavSatFix (best effort): the car's position,
//!                                sent to the caster as $GPGGA every gga_interval, so a
//!                                network caster builds a base station near the car
//! Publishes   sensors/gps/rtcm   rtcm_msgs/Message: one checked RTCM 3 frame a message
//!                                (ublox_dgnss reads /ntrip_client/rtcm: remap it here)
//! Writes      serial_port        the same frames, raw, to a serial port wired to the
//!                                receiver's own UART (optional; '' = off)
//! Parameters  host (''), port (2101), mountpoint (''), ntrip_version (2: 1 or 2),
//!             gga_interval (10.0 s; 0 = never), stall_timeout (10.0 s),
//!             credentials_file ('~/.config/aav/ntrip.env'), serial_port (''),
//!             serial_baud (38400), frame_id ('gps_link')
//!
//! The login comes from AAV_NTRIP_USER and AAV_NTRIP_PASSWORD, or from credentials_file
//! (user= and password= lines); never from a parameter, so it never lands in a launch
//! file, a bag or `ros2 param dump`. The password is never logged.
//!
//! Watching itself (aav_watch): parameters watch, trace, trace_dir, all off by default;
//! watch:=true also publishes system/ntrip_client/health (DiagnosticArray, 1 Hz).

use std::io::Write as _;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, PoisonError};
use std::thread;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use anyhow::{bail, Context as _, Result};
use ntrip_core::credentials::{PASSWORD_VAR, USER_VAR};
use ntrip_core::gga::UtcSeconds;
use ntrip_core::{
    run, Caster, ClientEvent, ClientSettings, Credentials, Frame, Gga, GgaQuality, SessionSettings,
    Version,
};
use rclrs::*;
use ros_env::rtcm_msgs::msg::Message as Rtcm;
use ros_env::sensor_msgs::msg::NavSatFix;
use ros_env::std_msgs::msg::Header;
use watch_rclrs::Watch;

/// A position older than this isn't sent to the caster.
const FIX_FRESH: Duration = Duration::from_secs(5);

struct Params {
    host: ReadOnlyParameter<Arc<str>>,
    port: ReadOnlyParameter<i64>,
    mountpoint: ReadOnlyParameter<Arc<str>>,
    ntrip_version: ReadOnlyParameter<i64>,
    gga_interval: ReadOnlyParameter<f64>,
    stall_timeout: ReadOnlyParameter<f64>,
    credentials_file: ReadOnlyParameter<Arc<str>>,
    serial_port: ReadOnlyParameter<Arc<str>>,
    serial_baud: ReadOnlyParameter<i64>,
    frame_id: ReadOnlyParameter<Arc<str>>,
}

impl Params {
    fn declare(node: &Node) -> Result<Self> {
        fn param<T: ParameterVariant + 'static>(
            node: &Node,
            name: &str,
            default: T,
        ) -> Result<ReadOnlyParameter<T>> {
            Ok(node.declare_parameter(name).default(default).read_only()?)
        }
        Ok(Self {
            host: param(node, "host", "".into())?,
            port: param(node, "port", 2101)?,
            mountpoint: param(node, "mountpoint", "".into())?,
            ntrip_version: param(node, "ntrip_version", 2)?,
            gga_interval: param(node, "gga_interval", 10.0)?, // s
            stall_timeout: param(node, "stall_timeout", 10.0)?, // s
            credentials_file: param(node, "credentials_file", "~/.config/aav/ntrip.env".into())?,
            serial_port: param(node, "serial_port", "".into())?,
            serial_baud: param(node, "serial_baud", 38_400)?,
            frame_id: param(node, "frame_id", "gps_link".into())?,
        })
    }
}

fn seconds(name: &str, value: f64) -> Result<Duration> {
    Duration::try_from_secs_f64(value).with_context(|| format!("{name}:={value}: not seconds"))
}

/// The login: the environment first, then the file. `None`: no login.
fn login(file: &str) -> Result<Option<Credentials>> {
    if let Some(c) = Credentials::from_env_values(
        std::env::var(USER_VAR).ok(),
        std::env::var(PASSWORD_VAR).ok(),
    ) {
        return Ok(Some(c));
    }
    let path = match (file.strip_prefix("~/"), std::env::var_os("HOME")) {
        (Some(rest), Some(home)) => std::path::Path::new(&home).join(rest),
        _ => std::path::PathBuf::from(file),
    };
    match std::fs::read_to_string(&path) {
        Ok(text) => Credentials::parse(&text).with_context(|| path.display().to_string()),
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok(None),
        Err(e) => Err(e).with_context(|| path.display().to_string()),
    }
}

fn quality(status: i8) -> Option<GgaQuality> {
    // sensor_msgs/NavSatStatus: -1 no fix, 0 fix, 1 SBAS, 2 GBAS (ground-based: RTK).
    match status {
        0 => Some(GgaQuality::Gps),
        1 => Some(GgaQuality::Differential),
        2 => Some(GgaQuality::RtkFixed),
        _ => None,
    }
}

fn unix_now() -> f64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0.0, |d| d.as_secs_f64())
}

fn main() -> Result<()> {
    let context = Context::default_from_env()?;
    let mut executor = context.create_basic_executor();
    let node = executor.create_node("ntrip_client")?;
    let watch = Watch::new(&node)?;
    let params = Params::declare(&node)?;

    let host = params.host.get().to_string();
    let mountpoint = params.mountpoint.get().to_string();
    if host.is_empty() || mountpoint.is_empty() {
        bail!("ntrip_client: set host and mountpoint (config/ntrip.yaml, or host:=... mountpoint:=...)");
    }
    let caster = Caster {
        host,
        port: u16::try_from(params.port.get()).context("port: 1 to 65535")?,
        mountpoint,
        version: params
            .ntrip_version
            .get()
            .to_string()
            .parse::<Version>()
            .map_err(anyhow::Error::msg)?,
    };
    let gga_every = params.gga_interval.get();
    let settings = ClientSettings {
        session: SessionSettings {
            gga_interval: (gga_every > 0.0)
                .then(|| seconds("gga_interval", gga_every))
                .transpose()?,
            stall_timeout: seconds("stall_timeout", params.stall_timeout.get())?,
        },
        ..ClientSettings::default()
    };
    let login = login(&params.credentials_file.get())?;
    log_info!(
        node.logger(),
        "ntrip_client: {}:{}/{} (NTRIP {:?}), {}",
        caster.host,
        caster.port,
        caster.mountpoint,
        caster.version,
        login
            .as_ref()
            .map_or("no login".to_string(), ToString::to_string)
    );

    let serial_name = params.serial_port.get().to_string();
    let mut serial = if serial_name.is_empty() {
        None
    } else {
        let baud = u32::try_from(params.serial_baud.get()).context("serial_baud")?;
        let port = serialport::new(&serial_name, baud)
            .timeout(Duration::from_millis(500))
            .open()
            .with_context(|| format!("serial_port {serial_name}"))?;
        log_info!(
            node.logger(),
            "ntrip_client: also writing RTCM to {serial_name} at {baud} baud"
        );
        Some(port)
    };

    // The newest fix, as a GGA, and when it came.
    let latest: Arc<Mutex<Option<(Gga, Instant)>>> = Arc::new(Mutex::new(None));
    let _fix_sub = {
        let latest = Arc::clone(&latest);
        node.create_subscription(
            "sensors/gps/fix".keep_last(10).best_effort(),
            watch.sub("sensors/gps/fix", move |fix: NavSatFix| {
                let Some(q) = quality(fix.status.status) else {
                    return;
                };
                let gga = Gga {
                    time: UtcSeconds::from_unix(unix_now()),
                    latitude: fix.latitude,
                    longitude: fix.longitude,
                    altitude: fix.altitude,
                    quality: q,
                    // NavSatFix carries neither: plausible values; casters use the position.
                    satellites: 10,
                    hdop: 1.0,
                };
                *latest.lock().unwrap_or_else(PoisonError::into_inner) =
                    Some((gga, Instant::now()));
            }),
        )?
    };
    let out: Publisher<Rtcm> = node.create_publisher("sensors/gps/rtcm")?;
    let frame_id = params.frame_id.get().to_string();

    let stop = Arc::new(AtomicBool::new(false));
    let commands = Arc::clone(executor.commands());
    {
        let stop = Arc::clone(&stop);
        let commands = Arc::clone(&commands);
        ctrlc::set_handler(move || {
            stop.store(true, Ordering::SeqCst);
            commands.halt_spinning();
        })?;
    }

    let worker = {
        let node = Arc::clone(&node);
        let stop = Arc::clone(&stop);
        thread::spawn(move || {
            let logger = node.logger().clone();
            let mut count = 0u64;
            let gga = || {
                let held = latest.lock().unwrap_or_else(PoisonError::into_inner);
                let (gga, at) = held.as_ref()?;
                if at.elapsed() > FIX_FRESH {
                    return None;
                }
                Gga {
                    time: UtcSeconds::from_unix(unix_now()),
                    ..*gga
                }
                .sentence()
            };
            let on_frame = |frame: Frame| {
                count += 1;
                if count == 1 {
                    log_info!(
                        &logger,
                        "ntrip_client: corrections flowing (first message {})",
                        frame.message_number()
                    );
                }
                if let Some(port) = serial.as_mut() {
                    if let Err(e) = port.write_all(frame.bytes()) {
                        log_warn!(logger.throttle(Duration::from_secs(5)), "serial_port: {e}");
                    }
                }
                let msg = Rtcm {
                    header: Header {
                        stamp: node.get_clock().now().to_ros_msg().unwrap_or_default(),
                        frame_id: frame_id.clone(),
                    },
                    message: frame.into_bytes(),
                };
                if let Err(e) = out.publish(msg) {
                    log_warn!(
                        logger.throttle(Duration::from_secs(5)),
                        "sensors/gps/rtcm: {e}"
                    );
                }
            };
            let on_event = |event: ClientEvent| match event {
                ClientEvent::Connected => log_info!(&logger, "ntrip_client: connected"),
                ClientEvent::ConnectFailed(why) => {
                    log_warn!(&logger, "ntrip_client: can't connect: {why}");
                }
                ClientEvent::Ended(end) => log_warn!(&logger, "ntrip_client: {end}"),
                ClientEvent::Waiting(wait) => {
                    log_info!(
                        &logger,
                        "ntrip_client: trying again in {} s",
                        wait.as_secs_f64()
                    );
                }
            };
            run(
                &caster,
                login.as_ref(),
                &settings,
                &stop,
                gga,
                on_frame,
                on_event,
            );
        })
    };

    executor.spin(SpinOptions::default()).first_error()?;
    stop.store(true, Ordering::SeqCst);
    if worker.join().is_err() {
        bail!("the NTRIP thread panicked");
    }
    Ok(())
}
