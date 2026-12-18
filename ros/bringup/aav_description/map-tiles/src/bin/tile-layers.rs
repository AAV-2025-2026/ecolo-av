//! Write the stops, objects, scene and lane layers into a tiles folder (map-tiles,
//! `docs/map-tiles.md`). `pixi run campus` runs it after `chunk-map` and `ndt-chunks`.
//!
//! ```text
//! tile-layers <tiles> [--datum LAT,LON] [--stops LANES_YAML] [--objects OBJECTS_YAML]
//!             [--scene WORLD_SDF] [--lanemap LANEMAP_YAML]
//! ```
//!
//! `--stops`: a `lanes.yaml` with `stops:`. `--objects`: a world's `objects.yaml`.
//! `--scene`: a world's SDF (`campus.sdf`), its meshes cut into `scene/` (the screens in the
//! browser, step 3). `--lanemap`: a lane layer in one file (`lanemap-import`'s), each item
//! into its home tile in `lanemap/`, `layers.lanemap` and `next_id` set; then the kerb
//! check against the folder's measured kerbs (`kerbs/`, if any): warnings only.
//! (`--osm`, the Lanelet2 `lanes/` layer, went on 18 Dec: `lanemap-import` reads a `.osm`.)

use std::fs;
use std::path::{Path, PathBuf};
use std::process::ExitCode;
use std::time::Instant;

use lanelet_map::LaneLayer;
use map_tiles::items::{objects_from_world_yaml, stops_from_lanes_yaml};
use map_tiles::scene::soups_from_world;
use map_tiles::write::{write_layers, Sources};

const USAGE: &str = "usage: tile-layers <tiles> [--datum LAT,LON] \
                     [--stops LANES_YAML] [--objects OBJECTS_YAML] [--scene WORLD_SDF] \
                     [--lanemap LANEMAP_YAML]";

#[derive(Debug, Default)]
struct Args {
    tiles: PathBuf,
    datum: Option<[f64; 2]>,
    stops: Option<PathBuf>,
    objects: Option<PathBuf>,
    scene: Option<PathBuf>,
    lanemap: Option<PathBuf>,
}

fn parse(mut args: impl Iterator<Item = String>) -> Result<Args, String> {
    let mut out = Args::default();
    let mut tiles = None;
    while let Some(arg) = args.next() {
        let mut value = || args.next().ok_or_else(|| format!("{arg} needs a value"));
        match arg.as_str() {
            "--osm" => {
                return Err(
                    "--osm went on 18 Dec: lanemap-import makes the lane layer from a \
                            .osm, then --lanemap"
                        .into(),
                )
            }
            "--stops" => out.stops = Some(value()?.into()),
            "--objects" => out.objects = Some(value()?.into()),
            "--scene" => out.scene = Some(value()?.into()),
            "--lanemap" => out.lanemap = Some(value()?.into()),
            "--datum" => {
                let text = value()?;
                let v: Vec<f64> = text
                    .split(',')
                    .map(|s| s.trim().parse())
                    .collect::<Result<_, _>>()
                    .map_err(|_| format!("--datum {text}: LAT,LON in degrees"))?;
                let [lat, lon] = v[..] else {
                    return Err(format!("--datum {text}: two numbers"));
                };
                out.datum = Some([lat, lon]);
            }
            other if other.starts_with("--") => return Err(format!("unknown option {other}")),
            other => tiles = Some(PathBuf::from(other)),
        }
    }
    out.tiles = tiles.ok_or("which tiles folder? (one with a chunks.yaml)")?;
    Ok(out)
}

fn read(path: &Path) -> Result<String, String> {
    fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))
}

fn run(args: &Args) -> Result<(), String> {
    let started = Instant::now();
    let stops = match &args.stops {
        Some(path) => Some(
            stops_from_lanes_yaml(&read(path)?).map_err(|e| format!("{}: {e}", path.display()))?,
        ),
        None => None,
    };
    let objects = match &args.objects {
        Some(path) => Some(
            objects_from_world_yaml(&read(path)?)
                .map_err(|e| format!("{}: {e}", path.display()))?,
        ),
        None => None,
    };
    let scene = args
        .scene
        .as_deref()
        .map(soups_from_world)
        .transpose()
        .map_err(|e| e.to_string())?;
    let lanemap = match &args.lanemap {
        Some(path) => Some(LaneLayer::from_yaml(&read(path)?, path).map_err(|e| e.to_string())?),
        None => None,
    };
    let sources = Sources {
        stops: stops.as_deref(),
        objects: objects.as_deref(),
        scene: scene.as_deref(),
        lanemap: lanemap.as_ref(),
        datum: args.datum,
    };
    let manifest = write_layers(&args.tiles, &sources).map_err(|e| e.to_string())?;
    let counts: Vec<String> = manifest
        .layers
        .iter()
        .map(|(layer, n)| format!("{layer} {n}"))
        .collect();
    println!(
        "tile-layers: {} (version {}): {} chunk files; {:.1} s",
        args.tiles.display(),
        manifest.version,
        counts.join(", "),
        started.elapsed().as_secs_f64()
    );
    // The kerb check (warnings only; no kerbs/ in the folder: nothing to say).
    if let Some(layer) = &lanemap {
        let warnings =
            map_tiles::kerb_check::check_folder(&args.tiles, layer).map_err(|e| e.to_string())?;
        for w in &warnings {
            println!("tile-layers: warning: {w}");
        }
    }
    Ok(())
}

fn main() -> ExitCode {
    match parse(std::env::args().skip(1)).and_then(|args| run(&args)) {
        Ok(()) => ExitCode::SUCCESS,
        Err(why) => {
            eprintln!("tile-layers: {why}\n{USAGE}");
            ExitCode::FAILURE
        }
    }
}
