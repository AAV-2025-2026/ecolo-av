//! Which algorithms a run uses, in words for a screen: planner, follower, localizers.
//!
//! No ROS. The launch file knows its choices (its launch arguments, already checked); this
//! turns them into rows of (what, which) for the cockpit's table, and one line for a
//! title. Unknown names are refused, so a screen never shows a planner that doesn't exist.
//! Ported from `algorithms.py` on 15 Dec (its Python went: git tag
//! `save/python-fallbacks-2026-12-15`); the same words.

use std::fmt;
use std::str::FromStr;

/// The planners the launch files know (`aav_description` `vehicle.PLANNERS`).
/// Nav2's went on 17 Nov (TODO 184): ours only.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Planner {
    /// Ours in Rust (`aav_planner`).
    Own,
}

impl Planner {
    /// Every planner, for checks against the launch's list.
    pub const ALL: [Self; 1] = [Self::Own];

    /// The launch's word for it.
    #[must_use]
    pub fn word(self) -> &'static str {
        match self {
            Self::Own => "own",
        }
    }

    fn describe(self) -> &'static str {
        match self {
            Self::Own => {
                "ours in Rust (aav_planner: the lattice, or Hybrid-A* with planner_search:=hybrid)"
            }
        }
    }
}

/// The path followers (`vehicle.TRACKERS`): the one MPC since 15 Dec (pure pursuit,
/// Stanley and LQR went on 26 Nov; the Python MPCs on 3 Dec; MPPI on 15 Dec).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Tracker {
    /// The one MPC (`aav_mpc`), the champion.
    Mpc,
}

impl Tracker {
    /// Every follower, for checks against the launch's list.
    pub const ALL: [Self; 1] = [Self::Mpc];

    /// The launch's word for it.
    #[must_use]
    pub fn word(self) -> &'static str {
        match self {
            Self::Mpc => "mpc",
        }
    }

    fn package(self) -> &'static str {
        match self {
            Self::Mpc => "aav_mpc",
        }
    }

    /// The champion has no "trial" beside its name.
    fn champion(self) -> bool {
        matches!(self, Self::Mpc)
    }
}

/// How a trial localizer is used: not at all, scored beside the EKFs, or fused into one.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Use {
    #[default]
    Off,
    Scored,
    Fused,
}

impl Use {
    /// From its two launch switches: fusing implies running.
    #[must_use]
    pub fn from_switches(on: bool, fused: bool) -> Self {
        if fused {
            Self::Fused
        } else if on {
            Self::Scored
        } else {
            Self::Off
        }
    }

    fn word(self) -> &'static str {
        match self {
            Self::Off => "off",
            Self::Scored => "scored",
            Self::Fused => "fused",
        }
    }
}

/// A name the run's words don't know, or choices that can't go together.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ChoiceError {
    /// `planner` is none of [`Planner::ALL`].
    UnknownPlanner(String),
    /// `tracker` is none of [`Tracker::ALL`].
    UnknownTracker(String),
    /// Voxels without a lidar: the cubes come from the lidar.
    VoxelsWithoutLidar,
}

impl fmt::Display for ChoiceError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::UnknownPlanner(name) => write!(f, "planner: {name:?} is none of own"),
            Self::UnknownTracker(name) => write!(f, "tracker: {name:?} is none of mpc"),
            Self::VoxelsWithoutLidar => {
                write!(
                    f,
                    "voxels: the cubes come from the lidar, and there is none"
                )
            }
        }
    }
}

impl std::error::Error for ChoiceError {}

impl FromStr for Planner {
    type Err = ChoiceError;

    fn from_str(s: &str) -> Result<Self, Self::Err> {
        Self::ALL
            .into_iter()
            .find(|p| p.word() == s)
            .ok_or_else(|| ChoiceError::UnknownPlanner(s.to_owned()))
    }
}

impl FromStr for Tracker {
    type Err = ChoiceError;

    fn from_str(s: &str) -> Result<Self, Self::Err> {
        Self::ALL
            .into_iter()
            .find(|t| t.word() == s)
            .ok_or_else(|| ChoiceError::UnknownTracker(s.to_owned()))
    }
}

/// The launch's switches, as the node's parameters give them, not yet checked.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Switches {
    pub profile: String,
    pub nav: bool,
    pub planner: String,
    pub tracker: String,
    pub lidar: bool,
    pub radar: bool,
    pub voxels: bool,
    pub amcl: bool,
    pub ndt: bool,
    pub ndt_ekf: bool,
    /// The peer-to-peer world's virtual people and cones (`virtual_things:=true`).
    pub virtual_things: bool,
}

impl Default for Switches {
    fn default() -> Self {
        Self {
            profile: "sim".to_owned(),
            nav: true,
            planner: "own".to_owned(),
            tracker: "mpc".to_owned(),
            lidar: false,
            radar: false,
            voxels: false,
            amcl: false,
            ndt: false,
            ndt_ekf: false,
            virtual_things: false,
        }
    }
}

/// One run's choices, checked.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Choices {
    pub profile: String,
    pub nav: bool,
    pub planner: Planner,
    pub tracker: Tracker,
    pub lidar: bool,
    pub radar: bool,
    pub voxels: bool,
    pub amcl: bool,
    pub ndt: Use,
    pub virtual_things: bool,
}

impl TryFrom<Switches> for Choices {
    type Error = ChoiceError;

    fn try_from(s: Switches) -> Result<Self, Self::Error> {
        if s.voxels && !s.lidar {
            return Err(ChoiceError::VoxelsWithoutLidar);
        }
        Ok(Self {
            planner: s.planner.parse()?,
            tracker: s.tracker.parse()?,
            ndt: Use::from_switches(s.ndt, s.ndt_ekf),
            profile: s.profile,
            nav: s.nav,
            lidar: s.lidar,
            radar: s.radar,
            voxels: s.voxels,
            amcl: s.amcl,
            virtual_things: s.virtual_things,
        })
    }
}

const SCORED_ONLY: &str = "on, scored only (drives nothing)";

impl Choices {
    /// The run's algorithms as (what, which) pairs, in the order a person reads them.
    #[must_use]
    pub fn rows(&self) -> Vec<(&'static str, String)> {
        let (planner, follower) = if self.nav {
            let trial = if self.tracker.champion() {
                ""
            } else {
                ", trial"
            };
            (
                self.planner.describe().to_owned(),
                format!(
                    "{} ({}{trial})",
                    self.tracker.word(),
                    self.tracker.package()
                ),
            )
        } else {
            let off = "off (no navigation: nav:=false)".to_owned();
            (off.clone(), off)
        };
        let mut sensors = Vec::new();
        if self.voxels {
            sensors.push("voxels: the lidar as 0.25 m cubes (trial)");
        } else if self.lidar {
            sensors.push("lidar scan");
        }
        if self.radar {
            sensors.push("radar");
        }
        let obstacles = if sensors.is_empty() {
            "none".to_owned()
        } else {
            sensors.join(" + ")
        };
        let mut global = "wheels, IMU, GPS, GPS heading".to_owned();
        if self.ndt == Use::Fused {
            global.push_str(", NDT pose (trial)");
        }
        let ndt = match self.ndt {
            Use::Off => "off",
            Use::Scored => SCORED_ONLY,
            Use::Fused => "on, into the global EKF",
        };
        let amcl = if self.amcl { SCORED_ONLY } else { "off" };
        let mut out = vec![
            ("run", self.profile.clone()),
            ("planner", planner),
            ("path follower", follower),
            ("obstacles", obstacles),
            ("local EKF", "wheels, IMU".to_owned()),
            ("global EKF", global),
            ("NDT", ndt.to_owned()),
            ("AMCL", amcl.to_owned()),
        ];
        if self.virtual_things {
            out.push((
                "virtual things",
                "on: other peers' people and cones (they only add caution)".to_owned(),
            ));
        }
        out
    }

    /// One short line: the planner, the follower and the trials that are on.
    #[must_use]
    pub fn summary(&self) -> String {
        let mut parts = if self.nav {
            vec![
                self.planner.word().to_owned(),
                self.tracker.word().to_owned(),
            ]
        } else {
            vec!["no navigation".to_owned()]
        };
        if self.voxels {
            parts.push("voxels".to_owned());
        }
        if self.ndt != Use::Off {
            parts.push(format!("NDT {}", self.ndt.word()));
        }
        if self.amcl {
            parts.push("AMCL scored".to_owned());
        }
        if self.virtual_things {
            parts.push("VIRTUAL things".to_owned());
        }
        parts.join(", ")
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn choices(s: Switches) -> Choices {
        Choices::try_from(s).expect("good choices")
    }

    fn table(c: &Choices) -> std::collections::HashMap<&'static str, String> {
        c.rows().into_iter().collect()
    }

    #[test]
    fn the_default_sim_run() {
        let c = choices(Switches {
            profile: "sim world:=road".into(),
            lidar: true,
            radar: true,
            ..Switches::default()
        });
        let t = table(&c);
        assert_eq!(t["run"], "sim world:=road");
        assert!(t["planner"].starts_with("ours"));
        assert_eq!(t["path follower"], "mpc (aav_mpc)");
        assert_eq!(t["obstacles"], "lidar scan + radar");
        assert_eq!(t["NDT"], "off");
        assert_eq!(t["AMCL"], "off");
        assert_eq!(c.summary(), "own, mpc");
    }

    #[test]
    fn the_rows_come_in_reading_order() {
        let keys: Vec<_> = choices(Switches::default())
            .rows()
            .into_iter()
            .map(|(k, _)| k)
            .collect();
        assert_eq!(
            keys,
            [
                "run",
                "planner",
                "path follower",
                "obstacles",
                "local EKF",
                "global EKF",
                "NDT",
                "AMCL"
            ]
        );
    }

    #[test]
    fn voxels_replace_the_flat_scan() {
        let c = choices(Switches {
            lidar: true,
            voxels: true,
            ..Switches::default()
        });
        assert!(table(&c)["obstacles"].starts_with("voxels"));
        assert!(c.summary().contains("voxels"));
    }

    #[test]
    fn voxels_without_a_lidar_are_refused() {
        let e = Choices::try_from(Switches {
            voxels: true,
            ..Switches::default()
        })
        .unwrap_err();
        assert_eq!(e, ChoiceError::VoxelsWithoutLidar);
        assert!(e.to_string().contains("lidar"));
    }

    #[test]
    fn a_fused_localizer_shows_in_its_ekf() {
        let c = choices(Switches {
            ndt: true,
            ndt_ekf: true,
            ..Switches::default()
        });
        let t = table(&c);
        assert!(t["global EKF"].contains("NDT pose"));
        assert_eq!(t["NDT"], "on, into the global EKF");
        assert_eq!(c.summary(), "own, mpc, NDT fused");
        let scored = choices(Switches {
            ndt: true,
            ..Switches::default()
        });
        assert!(table(&scored)["NDT"].starts_with("on, scored only"));
    }

    #[test]
    fn fusing_implies_running() {
        assert_eq!(Use::from_switches(false, true), Use::Fused);
        assert_eq!(Use::from_switches(true, false), Use::Scored);
        assert_eq!(Use::from_switches(false, false), Use::Off);
    }

    #[test]
    fn without_navigation_there_is_no_planner() {
        let c = choices(Switches {
            nav: false,
            ..Switches::default()
        });
        let t = table(&c);
        assert!(t["planner"].starts_with("off"));
        assert!(t["path follower"].starts_with("off"));
        assert_eq!(c.summary(), "no navigation");
    }

    #[test]
    fn unknown_names_are_refused() {
        let planner = Switches {
            planner: "astar".into(),
            ..Switches::default()
        };
        assert!(Choices::try_from(planner)
            .unwrap_err()
            .to_string()
            .starts_with("planner"));
        let tracker = Switches {
            tracker: "mppi".into(),
            ..Switches::default()
        };
        assert!(Choices::try_from(tracker)
            .unwrap_err()
            .to_string()
            .starts_with("tracker"));
    }

    #[test]
    fn it_knows_the_launchs_planners_and_trackers() {
        // aav_description's vehicle.py is the launch's list: PLANNERS ('own',) and
        // TRACKERS ('mpc',). Its test_vehicle.py checks the same words from its side.
        let planners: Vec<_> = Planner::ALL.iter().map(|p| p.word()).collect();
        let trackers: Vec<_> = Tracker::ALL.iter().map(|t| t.word()).collect();
        assert_eq!(planners, ["own"]);
        assert_eq!(trackers, ["mpc"]);
    }

    #[test]
    fn virtual_things_get_a_row_only_when_on() {
        assert!(!table(&choices(Switches::default())).contains_key("virtual things"));
        let on = choices(Switches {
            virtual_things: true,
            ..Switches::default()
        });
        assert!(table(&on)["virtual things"].starts_with("on"));
        assert!(on.summary().ends_with("VIRTUAL things"));
    }
}
