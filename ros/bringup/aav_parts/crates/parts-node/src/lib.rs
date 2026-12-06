//! What the two nodes share: `/system/parts` as a message, from parts-core's views.

use parts_core::SlotView;
use ros_env::aav_interfaces::msg::{PartSlot, Parts};
use ros_env::builtin_interfaces::msg::Time;
use ros_env::std_msgs::msg::Header;

/// `/system/parts`' topic: one publisher, the announcer or the keeper.
pub const PARTS_TOPIC: &str = "/system/parts";

/// A time in s as a ROS time (0 for None: the car started with it).
pub fn ros_time(seconds: Option<f64>) -> Time {
    let s = seconds.unwrap_or(0.0).max(0.0);
    let sec = s.floor();
    Time {
        sec: sec as i32,
        nanosec: ((s - sec) * 1e9) as u32,
    }
}

/// The views as `aav_interfaces/Parts`, stamped `stamp` (s).
pub fn parts_msg(views: &[SlotView], stamp: f64) -> Parts {
    Parts {
        header: Header {
            stamp: ros_time(Some(stamp)),
            frame_id: String::new(),
        },
        slots: views
            .iter()
            .map(|v| PartSlot {
                slot: v.slot.clone(),
                part: v.part.clone(),
                source_kind: v.source,
                state: v.state.code(),
                why: v.why.clone(),
                swapped_by: v.swapped_by.clone(),
                swapped_at: ros_time(v.swapped_at),
                allowed: v.allowed.clone(),
                component: v.component.clone(),
            })
            .collect(),
    }
}

/// Wall-clock time now, s since 1970 (the swaps' clock and `swapped_at`).
pub fn wall_now() -> f64 {
    std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map_or(0.0, |d| d.as_secs_f64())
}
