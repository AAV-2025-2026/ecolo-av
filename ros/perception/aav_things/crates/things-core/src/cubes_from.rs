//! Which cubes `things` groups (`cubes_from`): the live cloud's, or only those the baked map
//! doesn't hold (the one voxel map's `/perception/voxel_map/new`; the design's
//! `things_source:=voxel_map`, `docs/designs/2026-12-14_one-voxel-map.md`).

use std::fmt;

/// Where `things` takes its cubes from.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub enum CubesFrom {
    /// `/perception/voxels/cubes`: every cube of this cloud (in memory in the lidar group).
    #[default]
    Voxels,
    /// `/perception/voxel_map/new`: the cubes not on the baked map (map subtraction), where
    /// a baked background exists (the Lab, a hall, the campus). Always its topic.
    VoxelMap,
}

impl CubesFrom {
    /// The parameter's word: `voxels` or `voxel_map`.
    #[must_use]
    pub fn name(self) -> &'static str {
        match self {
            Self::Voxels => "voxels",
            Self::VoxelMap => "voxel_map",
        }
    }

    /// The topic the cubes come on (base_link, x y z).
    #[must_use]
    pub fn topic(self) -> &'static str {
        match self {
            Self::Voxels => "/perception/voxels/cubes",
            Self::VoxelMap => "/perception/voxel_map/new",
        }
    }

    /// May the lidar group hand the cubes over in memory? Only `voxels`' own.
    #[must_use]
    pub fn in_memory(self) -> bool {
        self == Self::Voxels
    }

    /// The parameter's word read (any case, spaces trimmed).
    ///
    /// # Errors
    ///
    /// A sentence for the log when it is neither word.
    pub fn parse(word: &str) -> Result<Self, String> {
        match word.trim().to_lowercase().as_str() {
            "voxels" | "" => Ok(Self::Voxels),
            "voxel_map" => Ok(Self::VoxelMap),
            other => Err(format!("cubes_from:={other}: voxels or voxel_map")),
        }
    }
}

impl fmt::Display for CubesFrom {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.name())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_words_and_their_topics() {
        assert_eq!(CubesFrom::parse("voxels"), Ok(CubesFrom::Voxels));
        assert_eq!(CubesFrom::parse(""), Ok(CubesFrom::default()));
        assert_eq!(CubesFrom::parse(" Voxel_Map "), Ok(CubesFrom::VoxelMap));
        assert_eq!(CubesFrom::VoxelMap.topic(), "/perception/voxel_map/new");
        assert_eq!(CubesFrom::Voxels.topic(), "/perception/voxels/cubes");
        assert!(CubesFrom::parse("scan")
            .unwrap_err()
            .contains("voxels or voxel_map"));
    }

    #[test]
    fn only_the_voxels_own_cubes_come_in_memory() {
        assert!(CubesFrom::Voxels.in_memory());
        assert!(!CubesFrom::VoxelMap.in_memory());
        assert_eq!(CubesFrom::VoxelMap.to_string(), "voxel_map");
    }
}
