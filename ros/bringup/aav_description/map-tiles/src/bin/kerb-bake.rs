//! The map joiner's step 9: the kerbs an area's drives saw, as lines, into the tiles
//! folder `tile-join` just wrote (map-tiles, `docs/map-tiles.md`, "Kerbs from drives").
//!
//! ```text
//! kerb-bake <area map> --tiles DIR [--area ID] [--vehicle FILE] [--root DIR]
//! ```
//!
//! `<area map>`: what `pixi run map-area` writes (`passes.yaml`, `drives/<name>/poses.tum`);
//! each drive's bag is read from the folder `passes.yaml` names. `--tiles`: the new,
//! not yet approved folder `tile-join` wrote (an approved one is refused). `--area`: the
//! area's id in its `joined:` (the newest record if left out): its move and footprint place
//! the kerbs. `--vehicle`: the lidar's mount when a drive kept no `vehicle.yaml` of its own
//! (the repo's `vehicle.yaml` if left out). `--root`: what relative drive folders are from
//! (`.`). Writes `kerbs/i_j.yaml`; the area's old kerbs there are replaced. Then the lane
//! layer's kerb lines are checked against them (warnings only).

use std::path::{Path, PathBuf};
use std::process::ExitCode;
use std::time::Instant;

use map_tiles::kerb_check;
use map_tiles::kerbs::area::{lidar_mount, read_drives, vehicle_of};
use map_tiles::kerbs::finder::{drive_steps, Placing};
use map_tiles::kerbs::{agreed, layer, lines, KerbShape};
use map_tiles::Manifest;

const USAGE: &str =
    "usage: kerb-bake <area map> --tiles DIR [--area ID] [--vehicle FILE] [--root DIR]";

#[derive(Debug)]
struct Args {
    area_map: PathBuf,
    tiles: PathBuf,
    area: Option<String>,
    vehicle: PathBuf,
    root: PathBuf,
}

fn parse(mut args: impl Iterator<Item = String>) -> Result<Args, String> {
    let (mut area_map, mut tiles, mut area) = (None, None, None);
    let mut vehicle = Path::new(env!("CARGO_MANIFEST_DIR")).join("../config/vehicle.yaml");
    let mut root = PathBuf::from(".");
    while let Some(arg) = args.next() {
        let mut value = || args.next().ok_or_else(|| format!("{arg} needs a value"));
        match arg.as_str() {
            "--tiles" => tiles = Some(PathBuf::from(value()?)),
            "--area" => area = Some(value()?),
            "--vehicle" => vehicle = value()?.into(),
            "--root" => root = value()?.into(),
            other if other.starts_with("--") => return Err(format!("unknown option {other}")),
            other => area_map = Some(PathBuf::from(other)),
        }
    }
    Ok(Args {
        area_map: area_map.ok_or("which area map? (a map-area folder)")?,
        tiles: tiles.ok_or("--tiles: the folder tile-join wrote (chunks-<n>)")?,
        area,
        vehicle,
        root,
    })
}

fn run(args: &Args) -> Result<(), String> {
    let started = Instant::now();
    let manifest = Manifest::read(&args.tiles).map_err(|e| e.to_string())?;
    let joined = match &args.area {
        Some(id) => manifest.joined.iter().rev().find(|j| &j.area == id),
        None => manifest.joined.last(),
    }
    .ok_or_else(|| {
        format!(
            "{}: no joined: record{}: run tile-join first",
            args.tiles.display(),
            args.area
                .as_ref()
                .map(|a| format!(" for {a}"))
                .unwrap_or_default()
        )
    })?;
    let drives = read_drives(&args.area_map, &args.root).map_err(|e| e.to_string())?;
    let shape = KerbShape::default();
    if drives.len() < shape.min_drives {
        return Err(format!(
            "{} drive(s): a kerb needs {} drives that agree",
            drives.len(),
            shape.min_drives
        ));
    }
    let placing = Placing {
        moved: &joined.moved,
        footprint: &joined.footprint,
    };
    let mut per_drive = Vec::new();
    for drive in &drives {
        let mounting =
            lidar_mount(&vehicle_of(&drive.folder, &args.vehicle)).map_err(|e| e.to_string())?;
        let found = drive_steps(drive, mounting, placing).map_err(|e| e.to_string())?;
        println!(
            "kerb-bake: {}: {} clouds ({} without a pose), {} step squares in the footprint",
            drive.folder.display(),
            found.clouds,
            found.unposed,
            found.steps.len()
        );
        per_drive.push(found.steps);
    }
    let kept = agreed(&per_drive, &shape);
    let kerbs = lines(&kept, &shape);
    let metres: f64 = kerbs.iter().map(|k| k.length()).sum();
    let written = layer::write(&args.tiles, &joined.area, &kerbs).map_err(|e| e.to_string())?;
    println!(
        "kerb-bake: {}: {} steps agreed by {}+ drives; {} kerbs, {metres:.0} m, into {}/{} \
         ({} old ones of the area replaced; {:.1} s)",
        joined.area,
        kept.len(),
        shape.min_drives,
        written.added,
        args.tiles.display(),
        kerb_check::FOLDER,
        written.replaced,
        started.elapsed().as_secs_f64()
    );
    if args.tiles.join("lanemap").is_dir() {
        let layer = lanelet_map_layer(&args.tiles)?;
        let warnings = kerb_check::check_folder(&args.tiles, &layer).map_err(|e| e.to_string())?;
        for w in &warnings {
            println!("kerb-bake: warning: {w}");
        }
    }
    Ok(())
}

fn lanelet_map_layer(tiles: &Path) -> Result<lanelet_map::LaneLayer, String> {
    lanelet_map::LaneLayer::load(tiles)
        .map(|(layer, _)| layer)
        .map_err(|e| e.to_string())
}

fn main() -> ExitCode {
    match parse(std::env::args().skip(1)).and_then(|args| run(&args)) {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("kerb-bake: {e}\n{USAGE}");
            ExitCode::FAILURE
        }
    }
}
