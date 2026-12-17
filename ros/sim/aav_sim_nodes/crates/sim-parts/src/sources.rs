//! What Ravensim makes up, for `/system/source`: each simulated sensor's name and topic.
//!
//! `sim_adapter` turns the list into an `aav_interfaces/DataSource`, every entry SIM (or
//! STANDS). Which entries depend on the world: a world that renders sensors has the
//! cameras and the radar stand-in, and `lidar:=true` adds the roof lidar; `radar:=false`
//! leaves the radar out. The Python twin, `aav_sim_models/sources.py`, stays for
//! `sim.launch.py`.

/// The car's own readings: `sim_adapter`'s, unless the spine is in the loop (then
/// `spine_bridge` publishes and announces them).
pub const VEHICLE: [(&str, &str); 3] = [
    ("vehicle", "/vehicle/status"),
    ("odometry", "/vehicle/odom"),
    ("wheels", "/vehicle/wheels"),
];
/// Always there.
pub const ALWAYS: [(&str, &str); 2] = [
    ("imu", "/sensors/imu/data_raw"),
    ("gps", "/sensors/gps/fix"),
];
/// Only in a world that renders sensors.
pub const RENDERED: [(&str, &str); 4] = [
    ("camera_front_left", "/sensors/camera/front_left/image_raw"),
    (
        "camera_front_right",
        "/sensors/camera/front_right/image_raw",
    ),
    ("camera_rear", "/sensors/camera/rear/image_raw"),
    ("radar", "/sensors/radar/points"),
];
/// The roof lidar.
pub const LIDAR: (&str, &str) = ("lidar", "/sensors/lidar/points");

/// What this world has.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[allow(clippy::struct_excessive_bools)] // five switches, as the launch file's
pub struct World {
    /// The world renders sensors.
    pub rendered: bool,
    /// The roof lidar runs.
    pub lidar: bool,
    /// The radar stand-in runs.
    pub radar: bool,
    /// `sim_adapter` publishes the car's own readings (not with the spine).
    pub vehicle: bool,
    /// The cameras are drawn.
    pub cameras: bool,
}

/// (name, topic) for everything `sim_adapter` announces in this world.
#[must_use]
pub fn simulated(w: World) -> Vec<(&'static str, &'static str)> {
    let mut out: Vec<_> = if w.vehicle {
        VEHICLE.to_vec()
    } else {
        Vec::new()
    };
    out.extend(ALWAYS);
    if w.rendered {
        out.extend(
            RENDERED
                .into_iter()
                .filter(|(name, _)| if *name == "radar" { w.radar } else { w.cameras }),
        );
        if w.lidar {
            out.push(LIDAR);
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn names(w: World) -> Vec<&'static str> {
        simulated(w).into_iter().map(|(n, _)| n).collect()
    }

    const EMPTY: World = World {
        rendered: false,
        lidar: false,
        radar: false,
        vehicle: true,
        cameras: false,
    };

    #[test]
    fn an_empty_world_has_the_car_imu_and_gps() {
        assert_eq!(
            names(EMPTY),
            ["vehicle", "odometry", "wheels", "imu", "gps"]
        );
        // lidar:=true in a world that renders nothing adds nothing
        assert_eq!(
            names(World {
                lidar: true,
                ..EMPTY
            })
            .len(),
            5
        );
    }

    #[test]
    fn a_rendered_world_adds_the_cameras_radar_and_lidar() {
        let all = World {
            rendered: true,
            lidar: true,
            radar: true,
            vehicle: true,
            cameras: true,
        };
        let n = names(all);
        assert_eq!(n.len(), 10);
        assert_eq!(n.last(), Some(&"lidar"));
        assert!(!names(World {
            radar: false,
            ..all
        })
        .contains(&"radar"));
        assert!(!names(World {
            cameras: false,
            ..all
        })
        .contains(&"camera_rear"));
    }

    #[test]
    fn with_the_spine_the_car_is_the_bridges() {
        assert_eq!(
            names(World {
                vehicle: false,
                ..EMPTY
            }),
            ["imu", "gps"]
        );
    }
}
