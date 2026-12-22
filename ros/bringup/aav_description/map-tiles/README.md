# map-tiles

## Overview

**RavenTiles with every layer** (Ben, 1 Dec: "a route format that includes costmaps, ndt,
roads, lane marking, static objects, etc all together that is chunked and loaded as we
go"). A Rust crate with no ROS. The page: [docs/map-tiles.md](../../../../docs/map-tiles.md).

```text
 <tiles>/
 ├── chunks.yaml        the manifest: version 3, the grid, the layers, datum
 ├── fine/i_j.pgm       costmap, 0.25 m cells        (map-chunks writes it)
 ├── coarse/i_j.pgm     costmap, 1 m cells           (map-chunks)
 ├── ndt/i_j.pcd        NDT's points                 (ndt-core)
 ├── stops/i_j.yaml     the stop lines whose middle is in it
 ├── objects/i_j.yaml   the static objects touching it
 ├── scene/i_j.bin      the world's meshes in it (map_chunks::scene's bytes; version 3)
 ├── lanemap/i_j.yaml   the lane layer: lines, lanes, stop lines, each whole in its home tile (lanelet-map's)
 └── kerbs/i_j.yaml     the kerbs measured from drives (kerb-bake), each whole in its middle's chunk
```

## Interface

| Item | What |
|---|---|
| `Tiles::open(dir)` | read `chunks.yaml` (version 1, map-chunks' own, still reads: its layers are the folders there) |
| `Tiles::load(&want)` | every layer of the chunks wanted (`map_chunks::wanted`, or `all_at(keys, detail)`): `Loaded { costmap, ndt, stops, objects }`, each `None` if the folder hasn't the layer (the lane layer: `lanelet_map::LaneLayer::load`, whole) |
| `Tiles::keys(layer)`, `all_keys()` | the chunks with a file |
| `Manifest` (`read`, `write`, `has`, `skipped`, `joined`, `next_id`, `extra`) | `chunks.yaml`: the version read first (newer than 3 refused), then the layers; a layer name it doesn't know is skipped and kept in `skipped` with its count; `joined:` the map joiner's records; `next_id`: the lane layer's next new id; any other key kept in `extra`. `write` puts all of them back |
| `Layer` | `Fine`, `Coarse`, `Ndt`, `Stops`, `Objects`, `Scene`, `Lanemap`: folder, extension, a chunk's path; `Layer::named`. Lanelet2's `lanes` (`.osm`) and the manifest's `road_graph` went on 18 Dec (the lane layer plan's step 10, tag `save/lanes-osm-2026-12-18`): an old folder's are skipped and kept |
| `scene::cut(grid, &[Soup])`, `scene::read` | the world's triangles into chunks: long ones (over 32 m) split first, each to the chunk holding its middle; one chunk back |
| `scene::soups_from_world(sdf)` (feature `sdf`: `camera-core`) | a Ravensim world's visual meshes as soups, the water left whole |
| `Stop`, `Object` (`ObjectClass`, `ObjectSource`) | a stop line; a static object |
| `items::stops_from_lanes_yaml`, `objects_from_world_yaml` | the campus's `lanes.yaml` stops and `objects.yaml` |
| `write::write_layers(dir, &Sources)` | the stops, objects, scene and lane layers into a folder with a `chunks.yaml`, then the manifest as version 3; the lane layer (`Sources::lanemap`) sets `layers.lanemap` and raises `next_id`, never lowers it |
| `geom::line_chunks`, `ring_chunks`, `segment_touches` | which chunks a line or an outline touches |
| `join::join(&Join)`, `join::AreaMap::read`, `join::Footprint` (`read_area`, `reach`, `chunks_within`), `join::next_folder`, `join::Joined` | the map joiner: one area's map (`map-area`'s `ndt.pcd`, `map2d.yaml`, `labels.yaml`) into a new copy of the tiles, inside the area's footprint (its outline widened 12 m); unchanged files hard-linked; the changed chunks' `voxels/` made again from their new `ndt/` (`voxel-place`); the record in `joined:` |
| `join::line_up` (`join::lineup`) | before the cut: the area map lined up on the joined areas in a 30 m ring (a slide search, then `ndt-core`'s matcher); over 2 m, 3° or a 0.3 m fit refused; nothing joined: GPS alone, the match onto the guess recorded only |
| `link::adopt`, `point`, `approve`, `made_from`, `approval`, `linked` | `maps/campus/chunks`, the link to the approved `chunks-<n>/`: the first move (`chunks/` to `chunks-0/`), pointing only at an approved folder, Approve (refused for a stale `from:`); Python's twin `aav_description.tiles_link` |
| `kerb_check::check`, `check_folder`, `read_kerbs` | the lane layer's kerb lines against the tiles' `kerbs/` (lane layer plan step 8b): a kerb line more than `KERB_REACH` (0.3 m) from every kerb, a mapped kerb across a lane; warnings only, and none without a `kerbs/` folder (`kerb-bake` makes it) |
| `kerbs::agreed`, `kerbs::lines`, `KerbShape`, `KerbLine` | the joiner's step 9, no ROS: each drive's steps kept where 2 drives saw one within 0.2 m, averaged in 0.5 m knots, chained (1 m), smoothed, simplified (0.1 m); lines under 1 m dropped |
| `kerbs::layer::write(dir, area, &lines)` | `kerbs/i_j.yaml`: each kerb whole in its middle's chunk, `area:` on each; the area's old kerbs replaced, new ids after the highest; refused in an approved folder; a changed file renamed over (never written through a hard link), its `.gz`/`.br` removed |
| `kerbs::area::read_drives`, `lidar_mount` | `map-area`'s `passes.yaml` (each drive's folder and its move onto the first) and `drives/<name>/poses.tum`; `vehicle.yaml`'s `sensors.lidar_link` |
| `kerbs::finder::drive_steps`, `bag::for_each_cloud` (feature `bag`) | a drive's `/sensors/lidar/points` from its MCAP (the `mcap` crate's records, zstd chunks by `ruzstd`: no C), through the live step finder (`aav_voxels`' `voxels`: road fit, `steps`, `kerbs_only`), placed by its pose, its move onto the first drive and the join's move; only inside the footprint |
| `kerb-bake <area map> --tiles DIR [--area ID] [--vehicle F]` (a binary, feature `bag`) | the same from the command line, into the folder `tile-join` just wrote; then the lane layer's kerb warnings. `campus_areas.py --bake` runs it after `tile-join` |
| `tile-join <area map> --footprint F --tiles DIR [--out DIR]` (a binary) | the same from the command line: writes `chunks-<n+1>/` beside the tiles, then prints the `map_cells.py --chunks` line for `cells/` |
| `tile-layers <tiles> [--datum LAT,LON] [--stops F] [--objects F] [--scene WORLD.sdf] [--lanemap F]` (a binary, feature `sdf`) | the same from the command line (`--lanemap`: `lanemap-import`'s one file, tiled, then its kerb warnings); `pixi run campus` runs it (the campus: 2.5 s, 0.8 s without the scene) |

## Invariants

- The lane layer's items are each whole in their home tile (lanelet-map's rule), read whole.
- An object is in every chunk its outline touches (one id); a stop only in its middle's.
- A layer written replaces its folder whole. Layers not given are left as they were.
- A rewrite of `chunks.yaml` keeps the layers and keys this crate doesn't know.
- A join never writes over a folder, nor through a hard link: the folder it came from never changes.

## Testing

`cargo test --features sdf,bag` here (`tools/test.sh` runs it, with `cargo fmt` and `cargo clippy`).
