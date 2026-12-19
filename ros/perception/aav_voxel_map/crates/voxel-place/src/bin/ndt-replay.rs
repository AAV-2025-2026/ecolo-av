//! ndt-replay: NDT on a recorded drive, against the truth, with its cubes from the PCD
//! chunks (`pcd`, today's) or from the `voxels/` layer (`voxels`, the challenger): the
//! same clouds, the same settings, only the map differs.
//!
//! ```text
//! cargo run --release -p voxel-place --bin ndt-replay -- DRIVE.bin maps/campus/chunks pcd|voxels
//! ```
//!
//! DRIVE.bin: `ros/perception/aav_voxel_map/tools/clouds_from_bag.py` from a bag with the
//! lidar, the local odometry and Ravensim's truth. NDT starts on the truth's first pose
//! and is never told it again; the local odometry moves each guess on, as on the car.
//! The settings: `aav_ndt`'s `config/ndt.yaml`, with the campus's floor and score
//! (`aav_sim_models` `worlds.py`: `CAMPUS_NDT_FLOOR`, `CAMPUS_NDT_MIN_SCORE`).

use std::fs::File;
use std::io::{BufReader, Read};
use std::path::{Path, PathBuf};
use std::process::ExitCode;
use std::time::{Duration, Instant};

use map_chunks::files::read_grid;
use map_chunks::Point as FlatPoint;
use ndt_core::chunks::ChunkedPoints;
use ndt_core::cloud::BodyBox;
use ndt_core::{
    Ground, Localizer, LocalizerSettings, MapSettings, MatchSettings, Matcher, Mount, Outcome,
    Point, Pose2, ScanFilter,
};
use voxel_place::{matcher, ChunkedVoxels, LAYER};

/// `config/ndt.yaml`'s cubes, biggest first.
const CUBES: [f64; 3] = [4.0, 2.0, 1.0];

/// One recorded cloud.
struct Cloud {
    stamp: f64,
    odom: Pose2,
    truth: Pose2,
    points: Vec<Point>,
}

fn f64s<const N: usize>(r: &mut impl Read) -> Option<[f64; N]> {
    let mut out = [0.0; N];
    for v in &mut out {
        let mut b = [0u8; 8];
        r.read_exact(&mut b).ok()?;
        *v = f64::from_le_bytes(b);
    }
    Some(out)
}

fn next(r: &mut impl Read) -> Option<Cloud> {
    let [stamp, x, y, yaw, tx, ty, tyaw] = f64s::<7>(r)?;
    let mut n = [0u8; 4];
    r.read_exact(&mut n).ok()?;
    let n = usize::try_from(u32::from_le_bytes(n)).ok()?;
    let mut bytes = vec![0u8; n * 12];
    r.read_exact(&mut bytes).ok()?;
    let points = bytes
        .as_chunks::<12>()
        .0
        .iter()
        .map(|c| {
            let f = |i: usize| f64::from(f32::from_le_bytes([c[i], c[i + 1], c[i + 2], c[i + 3]]));
            Point::new(f(0), f(4), f(8))
        })
        .collect();
    Some(Cloud {
        stamp,
        odom: Pose2 { x, y, yaw },
        truth: Pose2 {
            x: tx,
            y: ty,
            yaw: tyaw,
        },
        points,
    })
}

/// Where NDT's cubes come from.
enum Map {
    Pcd(ChunkedPoints),
    Voxels(ChunkedVoxels),
}

impl Map {
    /// The chunks round `at`, and a new matcher if they changed.
    fn matcher(&mut self, at: [f64; 2]) -> Result<Option<Matcher>, String> {
        let settings = MatchSettings::default();
        match self {
            Map::Pcd(chunks) => {
                if !chunks
                    .update(FlatPoint::new(at[0], at[1]))
                    .map_err(|e| e.to_string())?
                {
                    return Ok(None);
                }
                Matcher::new_or_empty(&chunks.points(), &CUBES, MapSettings::with_cube, settings)
                    .map(Some)
                    .map_err(|e| e.to_string())
            }
            Map::Voxels(chunks) => {
                if !chunks.update(at).map_err(|e| e.to_string())? {
                    return Ok(None);
                }
                matcher(&chunks.map(), &CUBES, MapSettings::with_cube, settings)
                    .map(Some)
                    .map_err(|e| e.to_string())
            }
        }
    }
}

fn settings(c: &[f64; 12]) -> LocalizerSettings {
    LocalizerSettings {
        filter: ScanFilter {
            ground: Ground::Above(0.45),
            body: Some(BodyBox {
                min: [c[6], -c[8]],
                max: [c[7], c[8]],
            }),
            max_range: 45.0,
            thin: 1.0,
        },
        mount: Mount::from_xyz_rpy([c[0], c[1], c[2]], [c[3], c[4], c[5]]),
        min_score_per_point: 1.3,
        lost_after: 5,
        max_correction: (0.5, 5f64.to_radians()),
        covariance_scale: 7.5,
        variance_floor: [2.5e-5, 3.05e-6],
        ..LocalizerSettings::default()
    }
}

fn run(drive: &Path, chunks: &Path, from: &str) -> Result<(), String> {
    let mut r = BufReader::new(File::open(drive).map_err(|e| format!("{}: {e}", drive.display()))?);
    let mut magic = [0u8; 8];
    r.read_exact(&mut magic).map_err(|e| e.to_string())?;
    if &magic != b"AAVCLD1\n" {
        return Err(format!("{}: not a clouds file", drive.display()));
    }
    let header = f64s::<12>(&mut r).ok_or("short header")?;
    let grid = read_grid(chunks).map_err(|e| e.to_string())?;
    let mut map = match from {
        "pcd" => Map::Pcd(ChunkedPoints::new(&chunks.join("ndt"), grid)),
        "voxels" => Map::Voxels(ChunkedVoxels::new(&chunks.join(LAYER), grid)),
        other => return Err(format!("{other}: pcd or voxels")),
    };
    let first = next(&mut r).ok_or("no clouds")?;
    let start = first.truth;
    let built = Instant::now();
    let first_matcher = map
        .matcher([start.x, start.y])?
        .ok_or("no chunks round the start")?;
    let mut load = vec![built.elapsed().as_secs_f64() * 1e3];
    let levels: Vec<String> = first_matcher
        .levels()
        .map(|(side, n)| format!("{side} m: {n}"))
        .collect();
    let mut ndt = Localizer::new(first_matcher, settings(&header));
    let at = |s: f64| Duration::from_secs_f64(s.max(0.0));
    ndt.odom(at(first.stamp), first.odom);
    ndt.set_start(start, Some(at(first.stamp)));
    let (mut clouds, mut fits, mut far) = (0usize, 0usize, 0usize);
    let (mut errors, mut yaws, mut ms) = (Vec::new(), Vec::new(), Vec::new());
    let mut here = [start.x, start.y];
    let mut cloud = Some(first);
    while let Some(c) = cloud {
        let t = at(c.stamp);
        ndt.odom(t, c.odom);
        let took = Instant::now();
        let report = ndt.cloud(t, c.points);
        ms.push(took.elapsed().as_secs_f64() * 1e3);
        clouds += 1;
        if let Outcome::Pose(fit) = report.outcome {
            fits += 1;
            let off = (fit.pose.x - c.truth.x).hypot(fit.pose.y - c.truth.y);
            let turn = ndt_core::pose::wrap(fit.pose.yaw - c.truth.yaw)
                .abs()
                .to_degrees();
            errors.push(off);
            yaws.push(turn);
            far += usize::from(off > 1.0);
            here = [fit.pose.x, fit.pose.y];
        }
        let built = Instant::now();
        if let Some(m) = map.matcher(here)? {
            ndt.set_matcher(m);
            load.push(built.elapsed().as_secs_f64() * 1e3);
        }
        cloud = next(&mut r);
    }
    let mean = |v: &[f64]| v.iter().sum::<f64>() / v.len().max(1) as f64;
    let mut sorted = errors.clone();
    sorted.sort_by(f64::total_cmp);
    let pick = |q: usize| {
        sorted
            .get(sorted.len() * q / 100)
            .copied()
            .unwrap_or(f64::NAN)
    };
    println!(
        "{from}: {clouds} clouds, {fits} fits ({:.0} %), off {:.3} m mean, {:.3} m 95 %, {:.3} m worst, \
         {far} over 1 m; yaw {:.2} deg mean; {:.2} ms a cloud; map {:.0} ms to load ({} loads, {:.0} ms each); \
         cubes at the start {}",
        100.0 * fits as f64 / clouds.max(1) as f64,
        mean(&errors),
        pick(95),
        sorted.last().copied().unwrap_or(f64::NAN),
        mean(&yaws),
        mean(&ms),
        load[0],
        load.len(),
        mean(&load),
        levels.join(", ")
    );
    Ok(())
}

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let [drive, chunks, from] = &args[..] else {
        eprintln!("usage: ndt-replay <drive.bin> <chunks folder> pcd|voxels");
        return ExitCode::from(2);
    };
    match run(&PathBuf::from(drive), &PathBuf::from(chunks), from) {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("ndt-replay: {e}");
            ExitCode::FAILURE
        }
    }
}
