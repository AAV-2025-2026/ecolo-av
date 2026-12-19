//! lanemap-import: a Lanelet2 `.osm` read once into our lane layer (the lane layer plan,
//! step 2; Ben, 14 Dec: Lanelet2 stays as an importer only). No node reads `.osm` at run
//! time.
//!
//! ```text
//! lanemap-import <map.osm> <out lanemap.yaml> [--datum LAT,LON]
//! ```
//!
//! Writes one untiled file in the tile file's schema; `tile-layers --lanemap` puts each
//! item into its home tile. Prints the counts (lanes, lines, stop lines, two-way middles
//! made one) and the validator's summary; exit 1 if the map it made has an error.
//! `--datum`: where lat/lon points go when they carry no `local_x`/`local_y`.

use std::path::PathBuf;
use std::process::ExitCode;
use std::time::Instant;

use lanelet_map::validate::validate;
use lanelet_map::{Checks, LaneLayer, LaneletMap, Origin};

const USAGE: &str = "usage: lanemap-import <map.osm> <out lanemap.yaml> [--datum LAT,LON]";

fn parse() -> Result<(PathBuf, PathBuf, Origin), String> {
    let mut args = std::env::args().skip(1);
    let mut paths = Vec::new();
    let mut origin = Origin::default();
    while let Some(arg) = args.next() {
        if arg == "--datum" {
            let text = args.next().ok_or("--datum needs LAT,LON")?;
            let v: Vec<f64> = text
                .split(',')
                .map(|s| s.trim().parse())
                .collect::<Result<_, _>>()
                .map_err(|_| format!("--datum {text}: LAT,LON in degrees"))?;
            let [lat, lon] = v[..] else {
                return Err(format!("--datum {text}: two numbers"));
            };
            origin = Origin { lat, lon };
        } else if arg.starts_with("--") {
            return Err(format!("unknown option {arg}"));
        } else {
            paths.push(PathBuf::from(arg));
        }
    }
    let [osm, out] =
        <[PathBuf; 2]>::try_from(paths).map_err(|_| "two paths: the .osm, the output")?;
    Ok((osm, out, origin))
}

fn run() -> Result<bool, String> {
    let (osm, out, origin) = parse()?;
    let started = Instant::now();
    let text = std::fs::read_to_string(&osm).map_err(|e| format!("{}: {e}", osm.display()))?;
    let map = LaneletMap::from_osm(&text, origin).map_err(|e| format!("{}: {e}", osm.display()))?;
    let (layer, done) = LaneLayer::import(&map);
    std::fs::write(&out, layer.to_yaml()).map_err(|e| format!("{}: {e}", out.display()))?;
    let report = validate(&layer, &Checks::default());
    println!(
        "lanemap-import: {} -> {}: {} lanes, {} lines, {} stop lines; {} two-way middles made \
         one ({} lanes reversed); {} stop lines onto the lane leading in; {}; {:.1} s",
        osm.display(),
        out.display(),
        done.lanes,
        done.lines,
        done.stops,
        done.middles,
        done.reversed,
        done.stops_moved,
        report.summary(),
        started.elapsed().as_secs_f64()
    );
    for p in report.errors().take(20) {
        println!("  {p}");
    }
    Ok(report.ok())
}

fn main() -> ExitCode {
    match run() {
        Ok(true) => ExitCode::SUCCESS,
        Ok(false) => ExitCode::FAILURE,
        Err(why) => {
            eprintln!("lanemap-import: {why}\n{USAGE}");
            ExitCode::from(2)
        }
    }
}
