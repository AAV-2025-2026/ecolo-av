//! The lidar group's wiring, with no ROS (docs/designs/2026-12-13_lidar-merge.md).
//!
//! The program `lidar_group` runs up to four nodes in one process: `lidar_scan`, `voxels`,
//! `things` and `radar_clusters`. This crate says which ones run ([`Parts`], from the
//! program's `--nodes` argument), how they are joined ([`Plan`]: who holds the one cloud
//! subscription, which clouds go to `things` in memory), and hands a message from one
//! thread to another keeping only the newest ([`Newest`]), as a subscription of depth 1
//! does.

#![warn(missing_docs, clippy::missing_errors_doc, clippy::must_use_candidate)]

use std::fmt;
use std::str::FromStr;
use std::sync::{Arc, Mutex, PoisonError};

/// One of the four nodes in the group, by its ROS node name.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Part {
    /// `lidar_scan` (aav_lidar): the cloud flattened to a scan.
    LidarScan,
    /// `voxels` (aav_voxels): the cloud cut into cubes, the road, the kerbs.
    Voxels,
    /// `things` (aav_things): the cubes as tracked things.
    Things,
    /// `radar_clusters` (aav_radar_clusters): the radar's points grouped.
    RadarClusters,
}

impl Part {
    /// All four, in the order the program builds them.
    pub const ALL: [Self; 4] = [
        Self::LidarScan,
        Self::Voxels,
        Self::Things,
        Self::RadarClusters,
    ];

    /// The node's name: the same as its own program's.
    #[must_use]
    pub fn node_name(self) -> &'static str {
        match self {
            Self::LidarScan => "lidar_scan",
            Self::Voxels => "voxels",
            Self::Things => "things",
            Self::RadarClusters => "radar_clusters",
        }
    }
}

impl fmt::Display for Part {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.node_name())
    }
}

impl FromStr for Part {
    type Err = PartsError;

    fn from_str(s: &str) -> Result<Self, Self::Err> {
        Self::ALL
            .into_iter()
            .find(|p| p.node_name() == s)
            .ok_or_else(|| PartsError::Unknown(s.to_string()))
    }
}

/// Why the program's arguments name no nodes it can run.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum PartsError {
    /// A name that is not one of the four nodes.
    Unknown(String),
    /// `--nodes` with nothing after it, or only commas.
    Empty,
}

impl fmt::Display for PartsError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Unknown(name) => write!(
                f,
                "--nodes: {name:?} is not one of lidar_scan, voxels, things, radar_clusters"
            ),
            Self::Empty => f.write_str("--nodes: no nodes named"),
        }
    }
}

impl std::error::Error for PartsError {}

/// The nodes this process runs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Parts {
    on: [bool; 4],
}

impl Default for Parts {
    /// All four.
    fn default() -> Self {
        Self { on: [true; 4] }
    }
}

impl Parts {
    /// These nodes only.
    #[must_use]
    pub fn of(parts: &[Part]) -> Self {
        let mut on = [false; 4];
        for p in parts {
            on[*p as usize] = true;
        }
        Self { on }
    }

    /// The nodes from the program's arguments: `--nodes a,b,...` (before `--ros-args`);
    /// all four without it.
    ///
    /// # Errors
    ///
    /// [`PartsError`] for a name that is not one of the four, or an empty list.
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

    /// The nodes in a comma-separated list of their names.
    ///
    /// # Errors
    ///
    /// [`PartsError`] for a name that is not one of the four, or an empty list.
    pub fn from_list(list: &str) -> Result<Self, PartsError> {
        let parts = list
            .split(',')
            .map(str::trim)
            .filter(|s| !s.is_empty())
            .map(Part::from_str)
            .collect::<Result<Vec<_>, _>>()?;
        if parts.is_empty() {
            return Err(PartsError::Empty);
        }
        Ok(Self::of(&parts))
    }

    /// Whether this node runs.
    #[must_use]
    pub fn contains(self, part: Part) -> bool {
        self.on[part as usize]
    }

    /// The nodes that run, in [`Part::ALL`]'s order.
    pub fn iter(self) -> impl Iterator<Item = Part> {
        Part::ALL.into_iter().filter(move |p| self.contains(*p))
    }

    /// How the running nodes are joined.
    #[must_use]
    pub fn plan(self) -> Plan {
        let cloud_reader = if self.contains(Part::Voxels) {
            Some(Part::Voxels)
        } else if self.contains(Part::LidarScan) {
            Some(Part::LidarScan)
        } else {
            None
        };
        let things = self.contains(Part::Things);
        Plan {
            cloud_reader,
            cubes_in_memory: things && self.contains(Part::Voxels),
            radar_in_memory: things && self.contains(Part::RadarClusters),
        }
    }
}

/// How the running nodes are joined.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Plan {
    /// The node that holds the one subscription to `/sensors/lidar/points`, which feeds
    /// both the scan and the cubes: `voxels` when it runs (its odometry, for the kerbs,
    /// shares the same thread), else `lidar_scan`; none without either.
    pub cloud_reader: Option<Part>,
    /// `things` takes the cubes from `voxels` in memory, not from
    /// `/perception/voxels/cubes` (which `voxels` still publishes for the others).
    pub cubes_in_memory: bool,
    /// `things` takes the radar's clusters from `radar_clusters` in memory, not from
    /// `/perception/radar/clusters` (still published).
    pub radar_in_memory: bool,
}

/// What [`Newest::put`] did.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[must_use]
pub enum Put {
    /// The slot was empty: the reader must be woken to take it.
    Wake,
    /// The slot held one not yet taken: it is replaced, and the reader already woken
    /// will take this one instead.
    Replaced,
}

/// A slot holding only the newest message between two threads: a subscription of depth 1,
/// in memory. The writer [`put`](Self::put)s; when that says [`Put::Wake`], it wakes the
/// reader, which [`take`](Self::take)s whatever is newest by then.
#[derive(Debug)]
pub struct Newest<T> {
    slot: Arc<Mutex<Option<T>>>,
}

impl<T> Clone for Newest<T> {
    fn clone(&self) -> Self {
        Self {
            slot: Arc::clone(&self.slot),
        }
    }
}

impl<T> Default for Newest<T> {
    fn default() -> Self {
        Self {
            slot: Arc::new(Mutex::new(None)),
        }
    }
}

impl<T> Newest<T> {
    /// An empty slot.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// Puts a message in, in place of any not yet taken.
    pub fn put(&self, message: T) -> Put {
        // A panic while the lock was held left nothing half done: a slot is whole or empty.
        let mut slot = self.slot.lock().unwrap_or_else(PoisonError::into_inner);
        match slot.replace(message) {
            None => Put::Wake,
            Some(_) => Put::Replaced,
        }
    }

    /// Takes the newest message out, if one is waiting.
    #[must_use]
    pub fn take(&self) -> Option<T> {
        self.slot
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .take()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn all_four_without_nodes() {
        let parts = Parts::from_args(["--ros-args", "--nodes", "voxels"]).unwrap();
        assert_eq!(parts, Parts::default());
        assert_eq!(parts.iter().count(), 4);
    }

    #[test]
    fn nodes_by_name() {
        let parts = Parts::from_args(["--nodes", "voxels,things", "--ros-args"]).unwrap();
        assert_eq!(
            parts.iter().collect::<Vec<_>>(),
            [Part::Voxels, Part::Things]
        );
        assert_eq!(
            Parts::from_args(["--nodes=lidar_scan"]).unwrap(),
            Parts::of(&[Part::LidarScan])
        );
    }

    #[test]
    fn a_wrong_name_or_none_is_refused() {
        assert_eq!(
            Parts::from_list("voxels,cubes"),
            Err(PartsError::Unknown("cubes".into()))
        );
        assert_eq!(Parts::from_list(" , "), Err(PartsError::Empty));
        assert_eq!(Parts::from_args(["--nodes"]), Err(PartsError::Empty));
    }

    #[test]
    fn names_are_the_programs() {
        for p in Part::ALL {
            assert_eq!(p.node_name().parse::<Part>(), Ok(p));
        }
    }

    #[test]
    fn the_cloud_is_read_once_by_voxels_when_it_runs() {
        let all = Parts::default().plan();
        assert_eq!(all.cloud_reader, Some(Part::Voxels));
        assert!(all.cubes_in_memory && all.radar_in_memory);
        let scan = Parts::of(&[Part::LidarScan, Part::RadarClusters]).plan();
        assert_eq!(scan.cloud_reader, Some(Part::LidarScan));
        assert!(!scan.cubes_in_memory && !scan.radar_in_memory);
    }

    #[test]
    fn things_alone_reads_its_topics() {
        let plan = Parts::of(&[Part::Things]).plan();
        assert_eq!(plan.cloud_reader, None);
        assert!(!plan.cubes_in_memory && !plan.radar_in_memory);
    }

    #[test]
    fn newest_keeps_only_the_newest() {
        let slot = Newest::new();
        assert_eq!(slot.put(1), Put::Wake);
        assert_eq!(slot.put(2), Put::Replaced);
        assert_eq!(slot.take(), Some(2));
        assert_eq!(slot.take(), None);
        assert_eq!(slot.put(3), Put::Wake);
    }

    #[test]
    fn newest_across_threads() {
        let slot = Newest::new();
        let writer = slot.clone();
        std::thread::spawn(move || {
            for k in 0..100 {
                let _ = writer.put(k);
            }
        })
        .join()
        .unwrap();
        assert_eq!(slot.take(), Some(99));
    }
}
