//! What the kerb bake reads beside the bags: an area map's drives and where each one was
//! (`tools/map_area.py`'s output), and where the lidar sits (`vehicle.yaml`).
//!
//! ```text
//!  <area map>/passes.yaml              each drive: its folder, its move onto the first (onto_first)
//!  <area map>/drives/<name>/poses.tum  each drive's own poses (map-drive: KISS-SLAM, fitted to GPS)
//!  <drive>/vehicle.yaml, else the repo's   sensors.lidar_link: xyz, rpy
//!
//!  a cloud's pose in the area map = onto_first, then poses.tum's pose at the cloud's stamp
//! ```

use std::fs;
use std::path::{Path, PathBuf};

use serde::Deserialize;

use super::Pose;
use crate::TileError;

/// s: a cloud and its pose in `poses.tum` are this near in time, or the cloud is skipped
/// (`map_area.py`'s `STAMP_GAP`: the poses are written to the microsecond).
pub const STAMP_GAP: f64 = 0.005;

/// One drive of an area map.
#[derive(Clone, Debug, PartialEq)]
pub struct Drive {
    /// Its folder (the bag is in it, or in its `bag/`).
    pub folder: PathBuf,
    /// Its map moved onto the first drive's (none for the first).
    pub onto_first: Pose,
    /// Its own poses, by time (s), in its own map frame.
    pub poses: Poses,
}

/// A drive's poses, sorted by time.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Poses {
    stamps: Vec<f64>,
    poses: Vec<Pose>,
}

impl Poses {
    /// Read a TUM file: `t x y z qx qy qz qw` a line; the yaw from the quaternion.
    ///
    /// # Errors
    ///
    /// [`TileError::Bad`]: a line that isn't 8 numbers.
    pub fn parse(text: &str, path: &Path) -> Result<Self, TileError> {
        let mut rows: Vec<(f64, Pose)> = Vec::new();
        for (n, line) in text.lines().enumerate() {
            let line = line.trim();
            if line.is_empty() || line.starts_with('#') {
                continue;
            }
            let v: Vec<f64> = line
                .split_whitespace()
                .map(str::parse)
                .collect::<Result<_, _>>()
                .map_err(|e| TileError::Bad(path.to_path_buf(), format!("line {}: {e}", n + 1)))?;
            let [t, x, y, _, qx, qy, qz, qw] = v[..] else {
                return Err(TileError::Bad(
                    path.to_path_buf(),
                    format!("line {}: needs 8 numbers (t x y z qx qy qz qw)", n + 1),
                ));
            };
            let yaw = (2.0 * (qw * qz + qx * qy)).atan2(1.0 - 2.0 * (qy * qy + qz * qz));
            rows.push((t, Pose::new(x, y, yaw)));
        }
        rows.sort_by(|a, b| a.0.total_cmp(&b.0));
        Ok(Self {
            stamps: rows.iter().map(|r| r.0).collect(),
            poses: rows.into_iter().map(|r| r.1).collect(),
        })
    }

    /// How many.
    #[must_use]
    pub fn len(&self) -> usize {
        self.stamps.len()
    }

    /// None at all?
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.stamps.is_empty()
    }

    /// The pose nearest `stamp`, if it is within [`STAMP_GAP`].
    #[must_use]
    pub fn at(&self, stamp: f64) -> Option<Pose> {
        let i = self.stamps.partition_point(|&t| t < stamp);
        [i.checked_sub(1), Some(i)]
            .into_iter()
            .flatten()
            .filter(|&j| j < self.stamps.len())
            .min_by(|&a, &b| {
                (self.stamps[a] - stamp)
                    .abs()
                    .total_cmp(&(self.stamps[b] - stamp).abs())
            })
            .filter(|&j| (self.stamps[j] - stamp).abs() <= STAMP_GAP)
            .map(|j| self.poses[j])
    }
}

#[derive(Debug, Deserialize)]
struct PassesFile {
    #[serde(default)]
    passes: Vec<Pass>,
}

#[derive(Debug, Deserialize)]
struct Pass {
    drive: PathBuf,
    #[serde(default)]
    onto_first: OntoFirst,
}

#[derive(Debug, Default, Deserialize)]
struct OntoFirst {
    #[serde(default)]
    x_m: f64,
    #[serde(default)]
    y_m: f64,
    #[serde(default)]
    yaw_deg: f64,
}

fn read(path: &Path) -> Result<String, TileError> {
    fs::read_to_string(path).map_err(|e| TileError::Io(path.to_path_buf(), e))
}

/// An area map's drives (`passes.yaml`), each with its poses and its move onto the first.
/// A drive's folder as `passes.yaml` gives it, relative ones from `root` (the repo).
///
/// # Errors
///
/// [`TileError`]: `passes.yaml` or a drive's `poses.tum` missing or bad.
pub fn read_drives(area_map: &Path, root: &Path) -> Result<Vec<Drive>, TileError> {
    let path = area_map.join("passes.yaml");
    let file: PassesFile = serde_saphyr::from_str(&read(&path)?)
        .map_err(|e| TileError::Bad(path.clone(), e.to_string()))?;
    if file.passes.is_empty() {
        return Err(TileError::Bad(
            path,
            "no passes: not a map-area folder".into(),
        ));
    }
    file.passes
        .into_iter()
        .map(|pass| {
            let name = pass.drive.file_name().ok_or_else(|| {
                TileError::Bad(path.clone(), format!("drive {:?}: no name", pass.drive))
            })?;
            let tum = area_map.join("drives").join(name).join("poses.tum");
            let poses = Poses::parse(&read(&tum)?, &tum)?;
            let o = pass.onto_first;
            Ok(Drive {
                folder: if pass.drive.is_absolute() {
                    pass.drive
                } else {
                    root.join(pass.drive)
                },
                onto_first: Pose::new(o.x_m, o.y_m, o.yaw_deg.to_radians()),
                poses,
            })
        })
        .collect()
}

#[derive(Debug, Deserialize)]
struct VehicleFile {
    sensors: Sensors,
}

#[derive(Debug, Deserialize)]
struct Sensors {
    lidar_link: Mounting,
}

/// A sensor's place on the car, from `base_link` (`vehicle.yaml`'s `sensors:`).
#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
pub struct Mounting {
    /// m.
    pub xyz: [f64; 3],
    /// rad: roll, pitch, yaw.
    pub rpy: [f64; 3],
}

/// The lidar's mount from a `vehicle.yaml`.
///
/// # Errors
///
/// [`TileError`]: the file missing, or no `sensors.lidar_link` with `xyz` and `rpy`.
pub fn lidar_mount(vehicle_yaml: &Path) -> Result<Mounting, TileError> {
    let file: VehicleFile = serde_saphyr::from_str(&read(vehicle_yaml)?)
        .map_err(|e| TileError::Bad(vehicle_yaml.to_path_buf(), e.to_string()))?;
    Ok(file.sensors.lidar_link)
}

/// The `vehicle.yaml` a drive was recorded with: its own copy if it kept one, else `fallback`.
#[must_use]
pub fn vehicle_of(drive: &Path, fallback: &Path) -> PathBuf {
    let own = drive.join("vehicle.yaml");
    if own.is_file() {
        own
    } else {
        fallback.to_path_buf()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tum_poses_found_by_time() {
        // yaw 90 degrees: qz = qw = sqrt(0.5).
        let h = 0.5_f64.sqrt();
        let text = format!("2.0 1 2 0 0 0 {h} {h}\n1.0 0 0 0 0 0 0 1\n");
        let poses = Poses::parse(&text, Path::new("p.tum")).expect("parses");
        assert_eq!(poses.len(), 2);
        let p = poses.at(2.003).expect("within the gap");
        assert!((p.x - 1.0).abs() < 1e-12 && (p.yaw - std::f64::consts::FRAC_PI_2).abs() < 1e-9);
        assert_eq!(poses.at(1.5), None, "no pose near");
        assert_eq!(poses.at(0.999).map(|p| p.x), Some(0.0));
    }

    #[test]
    fn a_bad_tum_line_is_named() {
        let e = Poses::parse("1 2 3\n", Path::new("p.tum")).expect_err("short");
        assert!(e.to_string().contains("line 1"), "{e}");
    }

    #[test]
    fn drives_read_with_their_moves() {
        let dir = std::env::temp_dir().join(format!("kerbs-area-{}", std::process::id()));
        for name in ["d1", "d2"] {
            fs::create_dir_all(dir.join("drives").join(name)).expect("dir");
            fs::write(
                dir.join("drives").join(name).join("poses.tum"),
                "0 0 0 0 0 0 0 1\n",
            )
            .expect("tum");
        }
        fs::write(
            dir.join("passes.yaml"),
            "area: lot\npasses:\n- drive: /bags/d1\n  onto_first: {reference: true}\n\
             - drive: bags/d2\n  onto_first: {x_m: 0.5, y_m: -0.2, yaw_deg: 90.0, icp_fitness: 0.9}\n",
        )
        .expect("passes");
        let drives = read_drives(&dir, Path::new("/repo")).expect("reads");
        assert_eq!(drives[0].folder, PathBuf::from("/bags/d1"));
        assert_eq!(drives[0].onto_first, Pose::default());
        assert_eq!(drives[1].folder, PathBuf::from("/repo/bags/d2"));
        assert!((drives[1].onto_first.yaw - std::f64::consts::FRAC_PI_2).abs() < 1e-12);
        fs::remove_dir_all(&dir).ok();
    }

    #[test]
    fn the_lidar_mount_from_vehicle_yaml() {
        let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../config/vehicle.yaml");
        let m = lidar_mount(&root).expect("the repo's vehicle.yaml");
        assert!(m.xyz[2] > 1.0, "the roof lidar: {m:?}");
    }
}
