//! voxel-bake: a RavenTiles map's NDT points (`ndt/i_j.pcd`) into its `voxels/` layer
//! (the one voxel map's place map, levels 1 to 6), and `voxels: N` in `chunks.yaml`.
//!
//! ```text
//! cargo run --release -p voxel-place --bin voxel-bake -- maps/campus/chunks [keep]
//! ```
//!
//! `keep`: the finest level written (1, the default: 0.25 m, the costmap's; 3: only
//! NDT's 1, 2 and 4 m and up, a tenth of the size).

use std::path::PathBuf;
use std::process::ExitCode;
use std::time::Instant;

use voxel_map_core::Level;
use voxel_place::{bake_ndt, BAKE_LEVEL};

fn main() -> ExitCode {
    let Some(chunks) = std::env::args().nth(1).map(PathBuf::from) else {
        eprintln!("usage: voxel-bake <a map's chunks folder, with ndt/ in it>");
        return ExitCode::from(2);
    };
    let keep = match std::env::args()
        .nth(2)
        .map(|s| s.parse::<u8>().ok().and_then(Level::new))
    {
        None => BAKE_LEVEL,
        Some(Some(level)) if level >= BAKE_LEVEL => level,
        Some(_) => {
            eprintln!("voxel-bake: keep: a level from 1 to 6");
            return ExitCode::from(2);
        }
    };
    let start = Instant::now();
    match bake_ndt(&chunks, BAKE_LEVEL, keep) {
        Ok(done) => {
            println!(
                "{}: {} chunks, {} points into {} voxels ({keep} and up), {:.1} MB, {:.1} s",
                chunks.join(voxel_place::LAYER).display(),
                done.chunks,
                done.points,
                done.voxels,
                done.bytes as f64 / 1e6,
                start.elapsed().as_secs_f64()
            );
            ExitCode::SUCCESS
        }
        Err(e) => {
            eprintln!("voxel-bake: {e}");
            ExitCode::FAILURE
        }
    }
}
