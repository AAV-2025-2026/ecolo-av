//! What `stands_twin` and `lidar_merge` share: stamps, the announcement, the parameters'
//! readers. The rules themselves are `stands-core`'s, with no ROS.

use std::sync::Arc;

use anyhow::{Context as _, Result};
use rclrs::*;
use ros_env::aav_interfaces::msg::{DataSource, SensorSource};
use ros_env::builtin_interfaces::msg::Time;
use ros_env::std_msgs::msg::Header;

/// ns as ROS's stamp.
#[must_use]
pub fn stamp(ns: u64) -> Time {
    Time {
        sec: (ns / 1_000_000_000) as i32,
        nanosec: (ns % 1_000_000_000) as u32,
    }
}

/// A stamp as ns (a negative one as 0).
#[must_use]
pub fn nanoseconds(t: &Time) -> u64 {
    u64::try_from(t.sec).unwrap_or(0) * 1_000_000_000 + u64::from(t.nanosec)
}

/// A header at `ns` in `frame`.
#[must_use]
pub fn header(ns: u64, frame: &str) -> Header {
    Header {
        stamp: stamp(ns),
        frame_id: frame.into(),
    }
}

/// Say once, latched, that these topics carry STANDS data (`/system/source`): the real
/// car on its stands, fed a pose on the campus. Never REAL, never SIM. Keep the publisher
/// alive as long as the node.
///
/// # Errors
///
/// The publisher can't be made or the message can't be sent.
pub fn announce_stands(
    node: &Node,
    ns: u64,
    sensors: &[(&str, &str)],
) -> Result<Publisher<DataSource>> {
    let publisher = node.create_publisher::<DataSource>(
        "/system/source".keep_last(1).reliable().transient_local(),
    )?;
    publisher.publish(DataSource {
        header: header(ns, ""),
        announcer: node.name().to_string(),
        sensors: sensors
            .iter()
            .map(|(name, topic)| SensorSource {
                name: (*name).into(),
                topic: (*topic).into(),
                source: SensorSource::STANDS,
            })
            .collect(),
    })?;
    Ok(publisher)
}

/// The node clock's now, in ns (0 before a simulated clock has ticked).
#[must_use]
pub fn now_ns(clock: &Clock) -> u64 {
    u64::try_from(clock.now().nsec).unwrap_or(0)
}

/// Three numbers from a list parameter.
///
/// # Errors
///
/// The list isn't three long.
pub fn three(name: &str, values: Arc<[f64]>) -> Result<[f64; 3]> {
    <[f64; 3]>::try_from(&*values)
        .ok()
        .with_context(|| format!("parameter {name}: three numbers, not {}", values.len()))
}
