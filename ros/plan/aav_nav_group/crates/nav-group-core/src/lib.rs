//! Which of the navigation nodes the navigation group runs (TODO 23,
//! `docs/designs/2026-12-14_navigation-group.md`). No ROS.
//!
//! ```text
//! nav_group --nodes costmap,planner,navigator,velocity_smoother,mpc
//!   each part: its own thread and executor, its own node name, as its own program
//! ```

use std::{fmt, str::FromStr};

/// One navigation node the group can run.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Part {
    /// `costmap` (aav_costmap): the local and global costmaps.
    Costmap,
    /// `planner` (aav_planner): the path planner.
    Planner,
    /// `navigator` (aav_navigator): goals to plans to the follower.
    Navigator,
    /// `velocity_smoother` (aav_smoother): the follower's command, smoothed.
    Smoother,
    /// `mpc` (aav_mpc): a follower.
    Mpc,
    /// `mppi` (aav_mppi): the other follower.
    Mppi,
}

impl Part {
    /// Every part, in the order the group starts them.
    pub const ALL: [Part; 6] = [
        Part::Costmap,
        Part::Planner,
        Part::Navigator,
        Part::Smoother,
        Part::Mpc,
        Part::Mppi,
    ];

    /// The node's name: the same as in its own program.
    #[must_use]
    pub const fn node_name(self) -> &'static str {
        match self {
            Part::Costmap => "costmap",
            Part::Planner => "planner",
            Part::Navigator => "navigator",
            Part::Smoother => "velocity_smoother",
            Part::Mpc => "mpc",
            Part::Mppi => "mppi",
        }
    }

    /// Whether it follows the path (only one may run).
    #[must_use]
    pub const fn is_follower(self) -> bool {
        matches!(self, Part::Mpc | Part::Mppi)
    }
}

impl fmt::Display for Part {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.node_name())
    }
}

/// Why a list of parts was refused.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum PartsError {
    /// Not a navigation node's name.
    Unknown(String),
    /// No parts at all.
    Empty,
    /// A name twice.
    Twice(Part),
    /// Both followers: exactly one follows the path.
    TwoFollowers,
}

impl fmt::Display for PartsError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            PartsError::Unknown(name) => write!(
                f,
                "--nodes: {name:?} is not one of costmap, planner, navigator, \
                 velocity_smoother, mpc, mppi"
            ),
            PartsError::Empty => f.write_str("--nodes: no nodes named"),
            PartsError::Twice(part) => write!(f, "--nodes: {part} twice"),
            PartsError::TwoFollowers => {
                f.write_str("--nodes: mpc and mppi both; exactly one follows the path")
            }
        }
    }
}

impl std::error::Error for PartsError {}

impl FromStr for Part {
    type Err = PartsError;

    fn from_str(s: &str) -> Result<Self, Self::Err> {
        Part::ALL
            .into_iter()
            .find(|p| p.node_name() == s)
            .ok_or_else(|| PartsError::Unknown(s.to_owned()))
    }
}

/// The parts to run, in [`Part::ALL`]'s order.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Parts(Vec<Part>);

impl Default for Parts {
    /// The five of a drive: costmap, planner, navigator, smoother and mpc (`tracker:=mpc`,
    /// the default follower).
    fn default() -> Self {
        Parts(vec![
            Part::Costmap,
            Part::Planner,
            Part::Navigator,
            Part::Smoother,
            Part::Mpc,
        ])
    }
}

impl Parts {
    /// The parts from the program's arguments: `--nodes a,b` or `--nodes=a,b` before any
    /// `--ros-args`; the default five without it.
    ///
    /// # Errors
    ///
    /// [`PartsError`] for an unknown name, an empty list, a name twice or two followers.
    pub fn from_args<I, S>(args: I) -> Result<Self, PartsError>
    where
        I: IntoIterator<Item = S>,
        S: AsRef<str>,
    {
        let mut args = args.into_iter();
        while let Some(arg) = args.next() {
            match arg.as_ref() {
                "--ros-args" => break,
                "--nodes" => {
                    let list = args.next().ok_or(PartsError::Empty)?;
                    return Self::from_list(list.as_ref());
                }
                other => {
                    if let Some(list) = other.strip_prefix("--nodes=") {
                        return Self::from_list(list);
                    }
                }
            }
        }
        Ok(Self::default())
    }

    /// The parts in a comma-separated list of node names.
    ///
    /// # Errors
    ///
    /// [`PartsError`] for an unknown name, an empty list, a name twice or two followers.
    pub fn from_list(list: &str) -> Result<Self, PartsError> {
        let mut parts = list
            .split(',')
            .map(str::trim)
            .filter(|s| !s.is_empty())
            .map(Part::from_str)
            .collect::<Result<Vec<_>, _>>()?;
        if parts.is_empty() {
            return Err(PartsError::Empty);
        }
        parts.sort_unstable();
        if let Some(w) = parts.windows(2).find(|w| w[0] == w[1]) {
            return Err(PartsError::Twice(w[0]));
        }
        if parts.iter().filter(|p| p.is_follower()).count() > 1 {
            return Err(PartsError::TwoFollowers);
        }
        Ok(Parts(parts))
    }

    /// The parts, in order.
    pub fn iter(&self) -> impl Iterator<Item = Part> + '_ {
        self.0.iter().copied()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_default_is_a_drives_five() {
        let parts = Parts::from_args(["--ros-args", "--nodes", "mppi"]).expect("parts");
        let names: Vec<_> = parts.iter().map(Part::node_name).collect();
        assert_eq!(
            names,
            [
                "costmap",
                "planner",
                "navigator",
                "velocity_smoother",
                "mpc"
            ]
        );
    }

    #[test]
    fn a_list_is_read_in_either_form_and_put_in_order() {
        let a = Parts::from_args(["--nodes", "mppi, costmap"]).expect("parts");
        let b = Parts::from_args(["--nodes=costmap,mppi"]).expect("parts");
        assert_eq!(a, b);
        assert_eq!(a.iter().collect::<Vec<_>>(), [Part::Costmap, Part::Mppi]);
    }

    #[test]
    fn bad_lists_are_refused() {
        assert_eq!(
            Parts::from_list("costmap,smoother"),
            Err(PartsError::Unknown("smoother".into()))
        );
        assert_eq!(Parts::from_list(" , "), Err(PartsError::Empty));
        assert_eq!(
            Parts::from_list("planner,planner"),
            Err(PartsError::Twice(Part::Planner))
        );
        assert_eq!(Parts::from_list("mpc,mppi"), Err(PartsError::TwoFollowers));
        assert_eq!(Parts::from_args(["--nodes"]), Err(PartsError::Empty));
    }

    #[test]
    fn names_go_round() {
        for part in Part::ALL {
            assert_eq!(part.node_name().parse::<Part>(), Ok(part));
        }
    }
}
