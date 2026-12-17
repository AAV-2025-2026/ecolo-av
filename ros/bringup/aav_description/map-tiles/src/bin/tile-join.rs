//! The map joiner: one area's map from drives into a new copy of the campus tiles, inside
//! the area's footprint only (map-tiles, `docs/map-tiles.md`, "Joining a driven area").
//!
//! ```text
//! tile-join <area map> --footprint FILE --tiles DIR [--out DIR]
//! ```
//!
//! `<area map>`: what `pixi run map-area` writes (`ndt.pcd`, `map2d.yaml`, `labels.yaml`).
//! `--footprint`: a small YAML file, the area's id and its outline (`area:`, `ring:` or
//! `line:` with `half_width_m:`; `widen_m:` 12 if left out). `--tiles`: the tiles joined
//! from (`maps/campus/chunks`). `--out`: the new folder; `chunks-<n+1>` beside the tiles
//! if left out. Nothing is written over; the tiles joined from are never changed.

use std::fs;
use std::path::PathBuf;
use std::process::ExitCode;
use std::time::{Instant, SystemTime, UNIX_EPOCH};

use map_tiles::join::{join, next_folder, utc_stamp, AreaMap, Footprint, Join};

const USAGE: &str = "usage: tile-join <area map> --footprint FILE --tiles DIR [--out DIR]";

#[derive(Debug, Default)]
struct Args {
    area_map: PathBuf,
    footprint: PathBuf,
    tiles: PathBuf,
    out: Option<PathBuf>,
}

fn parse(mut args: impl Iterator<Item = String>) -> Result<Args, String> {
    let mut out = Args::default();
    let (mut area_map, mut footprint, mut tiles) = (None, None, None);
    while let Some(arg) = args.next() {
        let mut value = || args.next().ok_or_else(|| format!("{arg} needs a value"));
        match arg.as_str() {
            "--footprint" => footprint = Some(value()?.into()),
            "--tiles" => tiles = Some(value()?.into()),
            "--out" => out.out = Some(value()?.into()),
            other if other.starts_with("--") => return Err(format!("unknown option {other}")),
            other => area_map = Some(PathBuf::from(other)),
        }
    }
    out.area_map = area_map.ok_or("which area map? (a map-area folder)")?;
    out.footprint = footprint.ok_or("--footprint: the area's outline (a YAML file)")?;
    out.tiles = tiles.ok_or("--tiles: the tiles to join into (maps/campus/chunks)")?;
    Ok(out)
}

fn run(args: &Args) -> Result<(), String> {
    let started = Instant::now();
    let text = fs::read_to_string(&args.footprint)
        .map_err(|e| format!("{}: {e}", args.footprint.display()))?;
    let (area, footprint) =
        Footprint::read_area(&text).map_err(|e| format!("{}: {e}", args.footprint.display()))?;
    let map = AreaMap::read(&args.area_map).map_err(|e| e.to_string())?;
    let out = match &args.out {
        Some(out) => out.clone(),
        None => next_folder(&args.tiles).map_err(|e| e.to_string())?,
    };
    let now = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0, |d| d.as_secs());
    let report = join(&Join {
        source: &args.tiles,
        out: &out,
        area: &area,
        footprint: &footprint,
        map: &map,
        baked: utc_stamp(now),
    })
    .map_err(|e| e.to_string())?;
    let changed: Vec<String> = report
        .changed
        .iter()
        .map(|(layer, n)| format!("{layer} {n}"))
        .collect();
    println!(
        "tile-join: {area} into {} (from {}): files changed: {}; {:.1} s",
        out.display(),
        report.record.from,
        if changed.is_empty() {
            "none".to_owned()
        } else {
            changed.join(", ")
        },
        started.elapsed().as_secs_f64()
    );
    if !report.cells_to_remake.is_empty() {
        let keys: Vec<String> = report
            .cells_to_remake
            .iter()
            .map(ToString::to_string)
            .collect();
        let map_dir = out.parent().map_or_else(PathBuf::new, PathBuf::from);
        println!(
            "tile-join: cells/ of the changed chunks removed; make them again:\n  \
             python3 tools/map_cells.py {} --out {} --chunks {}",
            map_dir.display(),
            out.display(),
            keys.join(",")
        );
    }
    Ok(())
}

fn main() -> ExitCode {
    match parse(std::env::args().skip(1)).and_then(|args| run(&args)) {
        Ok(()) => ExitCode::SUCCESS,
        Err(why) => {
            eprintln!("tile-join: {why}\n{USAGE}");
            ExitCode::FAILURE
        }
    }
}
