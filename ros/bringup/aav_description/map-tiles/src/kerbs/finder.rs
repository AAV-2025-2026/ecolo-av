//! Each drive's clouds through the step finder (feature `bag`): the steps it saw, in the
//! joined tiles' frame, inside the area's footprint.
//!
//! ```text
//!  a cloud (lidar frame) ──mount──▶ base_link ──voxels: road fit, steps, kerbs_only──▶ steps
//!     ──pose at its stamp, the drive's move onto the first, the join's move──▶ tiles frame
//!     ──inside the footprint──▶ kept, one per 0.1 m square per drive (averaged)
//! ```
//!
//! The finder is the live one (`aav_voxels`' `steps.rs`) with its defaults, so the map's
//! kerbs are what the car itself sees: a rise of 0.10-0.5 m within 0.3 m, out to 12 m.

use std::collections::BTreeMap;

use map_chunks::Point as MapPoint;
use voxels::{cubes, kerbs_only, steps, usable, CubeShape, Mount, Point, StepShape};

use super::area::{Drive, Mounting};
use super::{Pose, Step};
use crate::bag::{self, BagError};
use crate::join::{Footprint, Moved};

/// m: one drive's steps are averaged in squares this size (the step finder's own cell).
pub const DRIVE_CELL_M: f64 = 0.1;

/// What one drive gave.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct DriveSteps {
    /// Its steps, one per [`DRIVE_CELL_M`] square, sorted by square.
    pub steps: Vec<Step>,
    /// Clouds read.
    pub clouds: usize,
    /// Clouds with no pose within `area::STAMP_GAP` (skipped).
    pub unposed: usize,
}

/// Where a drive's steps go: the area's footprint and the join's move.
#[derive(Clone, Copy, Debug)]
pub struct Placing<'a> {
    /// The join's move of the area map onto the tiles (`joined:`'s `moved`).
    pub moved: &'a Moved,
    /// Only steps inside it are kept.
    pub footprint: &'a Footprint,
}

/// One cloud's steps, in `base_link`, with each one's height over the fitted road.
#[must_use]
pub fn cloud_steps(base: &[Point], cube: &CubeShape, shape: &StepShape) -> Vec<(Point, f64)> {
    let found = cubes(base, cube);
    let good = usable(base, cube);
    let plane = found.road.plane();
    kerbs_only(
        steps(&good, shape),
        &good,
        &found.road,
        shape,
        cube.max_height,
    )
    .into_iter()
    .map(|p| {
        let h = p.z - plane.height(p.x, p.y);
        (p, h)
    })
    .collect()
}

#[derive(Default)]
struct Mean {
    sum: [f64; 3],
    n: f64,
}

/// One drive's steps from its bag.
///
/// # Errors
///
/// [`BagError`]: its bag missing or broken.
pub fn drive_steps(
    drive: &Drive,
    mounting: Mounting,
    placing: Placing<'_>,
) -> Result<DriveSteps, BagError> {
    let mount = Mount::new(mounting.xyz, mounting.rpy);
    let (cube, shape) = (CubeShape::default(), StepShape::default());
    let mut squares: BTreeMap<(i64, i64), Mean> = BTreeMap::new();
    let mut out = DriveSteps::default();
    bag::for_each_cloud(&drive.folder, |cloud| {
        out.clouds += 1;
        let Some(pose) = drive.poses.at(cloud.stamp) else {
            out.unposed += 1;
            return Ok(());
        };
        let car: Pose = drive.onto_first.then(pose);
        let points = cloud.xyz().map_err(|e| BagError::Cdr(e.to_string()))?;
        let base: Vec<Point> = points
            .iter()
            .map(|&[x, y, z]| mount.to_base(&Point::new(x, y, z)))
            .collect();
        for (p, h) in cloud_steps(&base, &cube, &shape) {
            let [x, y] = car.apply([p.x, p.y]);
            let at = placing.moved.apply(MapPoint::new(x, y));
            if !placing.footprint.contains(at) {
                continue;
            }
            let key = (
                (at.x / DRIVE_CELL_M).floor() as i64,
                (at.y / DRIVE_CELL_M).floor() as i64,
            );
            let m = squares.entry(key).or_default();
            m.sum[0] += at.x;
            m.sum[1] += at.y;
            m.sum[2] += h;
            m.n += 1.0;
        }
        Ok(())
    })?;
    out.steps = squares
        .into_values()
        .map(|m| Step {
            at: [m.sum[0] / m.n, m.sum[1] / m.n],
            height_m: m.sum[2] / m.n,
        })
        .collect();
    Ok(out)
}

#[cfg(test)]
mod tests {
    //! The whole bake on drives cast as the roof lidar casts them (8 lower rings, 2 degrees
    //! apart, 3 cm of range noise) past a 0.3 m kerb (the campus's: `campus_world.py`): bags, poses, the finder, the lines,
    //! the layer, read back by the kerb check's reader.

    use std::fs;
    use std::path::{Path, PathBuf};

    use map_chunks::Point as MapPoint;

    use super::*;
    use crate::bag::tests::{write_bag, xyz_cloud};
    use crate::join::Shape;
    use crate::kerbs::area::read_drives;
    use crate::kerbs::{agreed, layer, lines, KerbLine, KerbShape};

    const LIDAR: [f64; 3] = [0.49, 0.0, 1.52];
    /// The kerb's face, in the area map: y = 3, the grass 0.3 m up beyond it.
    const FACE_Y: f64 = 3.0;

    fn ground(_x: f64, y: f64) -> f64 {
        if y >= FACE_Y {
            0.3
        } else {
            0.0
        }
    }

    struct Noise(u64);

    impl Noise {
        fn gauss(&mut self, sigma: f64) -> f64 {
            let mut sum = 0.0;
            for _ in 0..12 {
                self.0 ^= self.0 << 13;
                self.0 ^= self.0 >> 7;
                self.0 ^= self.0 << 17;
                sum += (self.0 >> 11) as f64 / (1u64 << 53) as f64;
            }
            (sum - 6.0) * sigma
        }
    }

    /// One turn of the lidar from the car at `car` (map frame), in the lidar's frame.
    fn cast(car: Pose, noise: &mut Noise) -> Vec<[f64; 3]> {
        let mut out = Vec::new();
        for ring in 0..8 {
            let (se, ce) = (-15.0 + 2.0 * f64::from(ring)).to_radians().sin_cos();
            for step in 0..1800 {
                let (sa, ca) = (f64::from(step) * 0.2).to_radians().sin_cos();
                let dir = [ce * ca, ce * sa, se];
                let above = |t: f64| {
                    let [x, y] = car.apply([LIDAR[0] + t * dir[0], LIDAR[1] + t * dir[1]]);
                    LIDAR[2] + t * dir[2] - ground(x, y)
                };
                let (mut lo, mut t) = (0.5, 0.5);
                let hit = loop {
                    if t > 25.0 {
                        break None;
                    }
                    if above(t) <= 0.0 {
                        break Some(t);
                    }
                    lo = t;
                    t += 0.1;
                };
                let Some(mut hi) = hit else { continue };
                for _ in 0..12 {
                    let mid = 0.5 * (lo + hi);
                    if above(mid) <= 0.0 {
                        hi = mid;
                    } else {
                        lo = mid;
                    }
                }
                let r = hi + noise.gauss(0.03);
                out.push([r * dir[0], r * dir[1], r * dir[2]]);
            }
        }
        out
    }

    /// A drive past the kerb: its bag and its poses.tum, in the area folder `area`.
    fn drive(root: &Path, area: &Path, name: &str, y: f64, x0: f64, noise: &mut Noise) {
        let folder = root.join(name).join("bag");
        fs::create_dir_all(&folder).expect("bag dir");
        let mut clouds = Vec::new();
        let mut tum = String::new();
        // A cloud every metre (2.5 m/s at the lidar's 10 Hz, every 4th kept).
        for i in 0..21 {
            let (t, x) = (1.0 + f64::from(i), x0 + f64::from(i));
            clouds.push(xyz_cloud(t, &cast(Pose::new(x, y, 0.0), noise)));
            tum.push_str(&format!("{t:.6} {x} {y} 0 0 0 0 1\n"));
        }
        write_bag(&folder.join("bag_0.mcap"), &clouds, true);
        let poses = area.join("drives").join(name);
        fs::create_dir_all(&poses).expect("poses dir");
        fs::write(poses.join("poses.tum"), tum).expect("tum");
    }

    fn temp(name: &str) -> PathBuf {
        let dir = std::env::temp_dir().join(format!("kerb-bake-{name}-{}", std::process::id()));
        fs::remove_dir_all(&dir).ok();
        fs::create_dir_all(&dir).expect("temp");
        dir
    }

    #[test]
    fn two_drives_past_a_kerb_bake_one_line_on_it() {
        let root = temp("e2e");
        let area = root.join("area");
        let mut noise = Noise(0x9E37_79B9_7F4A_7C15);
        drive(&root, &area, "d1", 0.0, 0.0, &mut noise);
        drive(&root, &area, "d2", 0.6, 2.0, &mut noise);
        fs::write(
            area.join("passes.yaml"),
            "passes:\n- drive: d1\n  onto_first: {reference: true}\n\
             - drive: d2\n  onto_first: {x_m: 0.0, y_m: 0.0, yaw_deg: 0.0}\n",
        )
        .expect("passes");
        let drives = read_drives(&area, &root).expect("drives");
        // The join slid the area 0.5 m north: the kerb is at y = 3.5 in the tiles.
        let moved = Moved {
            y_m: 0.5,
            ..Moved::none(MapPoint::new(10.0, 0.0))
        };
        let ring = [(-2.0, -5.0), (26.0, -5.0), (26.0, 8.0), (-2.0, 8.0)]
            .map(|(x, y)| MapPoint::new(x, y))
            .to_vec();
        let footprint = Footprint::new(Shape::Ring(ring), 0.0).expect("footprint");
        let placing = Placing {
            moved: &moved,
            footprint: &footprint,
        };
        let mount = Mounting {
            xyz: LIDAR,
            rpy: [0.0; 3],
        };
        let per_drive: Vec<Vec<Step>> = drives
            .iter()
            .map(|d| {
                let found = drive_steps(d, mount, placing).expect("steps");
                assert_eq!((found.clouds, found.unposed), (21, 0));
                found.steps
            })
            .collect();
        assert!(per_drive.iter().all(|s| !s.is_empty()));
        let shape = KerbShape::default();
        let kept = agreed(&per_drive, &shape);
        let kerbs = lines(&kept, &shape);
        assert!(!kerbs.is_empty());
        let face = FACE_Y + 0.5;
        for k in &kerbs {
            for p in &k.points {
                assert!((p[1] - face).abs() <= 0.2, "{p:?} off the kerb at y {face}");
            }
            assert!((0.15..=0.35).contains(&k.height_m), "{}", k.height_m);
            assert_eq!(k.drives, 2);
        }
        let metres: f64 = kerbs.iter().map(KerbLine::length).sum();
        assert!(metres > 15.0, "{metres} m of kerb");

        // Into a tiles folder, and back through the kerb check's reader.
        let tiles = root.join("chunks-1");
        fs::create_dir_all(&tiles).expect("tiles");
        let grid = map_chunks::Grid::new(MapPoint::new(-64.0, -64.0), 64.0).expect("grid");
        crate::Manifest::new(grid).write(&tiles).expect("manifest");
        let written = layer::write(&tiles, "lot:T", &kerbs).expect("written");
        assert_eq!(written.added, kerbs.len());
        let back = crate::kerb_check::read_kerbs(&tiles)
            .expect("reads")
            .expect("a kerbs folder");
        assert_eq!(back.len(), kerbs.len());
        assert!(back.iter().all(|k| k.area.as_deref() == Some("lot:T")));
        fs::remove_dir_all(&root).ok();
    }

    #[test]
    fn steps_outside_the_footprint_are_dropped() {
        let root = temp("outside");
        let area = root.join("area");
        let mut noise = Noise(7);
        drive(&root, &area, "d1", 0.0, 0.0, &mut noise);
        fs::write(area.join("passes.yaml"), "passes:\n- drive: d1\n").expect("passes");
        let drives = read_drives(&area, &root).expect("drives");
        let moved = Moved::none(MapPoint::new(0.0, 0.0));
        // The footprint ends at y = 2: the kerb at y = 3 is outside it.
        let ring = [(-20.0, -20.0), (40.0, -20.0), (40.0, 2.0), (-20.0, 2.0)]
            .map(|(x, y)| MapPoint::new(x, y))
            .to_vec();
        let footprint = Footprint::new(Shape::Ring(ring), 0.0).expect("footprint");
        let found = drive_steps(
            &drives[0],
            Mounting {
                xyz: LIDAR,
                rpy: [0.0; 3],
            },
            Placing {
                moved: &moved,
                footprint: &footprint,
            },
        )
        .expect("steps");
        assert!(
            found.steps.is_empty(),
            "{:?}",
            &found.steps[..found.steps.len().min(3)]
        );
        fs::remove_dir_all(&root).ok();
    }
}
