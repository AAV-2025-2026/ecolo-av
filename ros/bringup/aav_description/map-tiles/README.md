# map-tiles

## Overview

**RavenTiles with every layer** (Ben, 1 Dec: "a route format that includes costmaps, ndt,
roads, lane marking, static objects, etc all together that is chunked and loaded as we
go"). A Rust crate with no ROS. The page: [docs/map-tiles.md](../../../../docs/map-tiles.md).

```text
 <tiles>/
 ├── chunks.yaml        the manifest: version 3, the grid, the layers, datum, road graph
 ├── fine/i_j.pgm       costmap, 0.25 m cells        (map-chunks writes it)
 ├── coarse/i_j.pgm     costmap, 1 m cells           (map-chunks)
 ├── ndt/i_j.pcd        NDT's points                 (ndt-core)
 ├── lanes/i_j.osm      the lanelets touching the chunk, whole (Lanelet2's format)
 ├── stops/i_j.yaml     the stop lines whose middle is in it
 ├── objects/i_j.yaml   the static objects touching it
 ├── scene/i_j.bin      the world's meshes in it (map_chunks::scene's bytes; version 3)
 └── lanemap/i_j.yaml   the lane layer: lines, lanes, stop lines, each whole in its home tile (lanelet-map's)
```

## Interface

| Item | What |
|---|---|
| `Tiles::open(dir)` | read `chunks.yaml` (version 1, map-chunks' own, still reads: its layers are the folders there) |
| `Tiles::load(&want)` | every layer of the chunks wanted (`map_chunks::wanted`, or `all_at(keys, detail)`): `Loaded { costmap, ndt, lanes, stops, objects }`, each `None` if the folder hasn't the layer |
| `Tiles::road_graph()` | the whole Lanelet2 map the manifest names, for routing |
| `Tiles::keys(layer)`, `all_keys()` | the chunks with a file |
| `Manifest` (`read`, `write`, `has`, `skipped`, `joined`, `next_id`, `extra`) | `chunks.yaml`: the version read first (newer than 3 refused), then the layers; a layer name it doesn't know is skipped and kept in `skipped` with its count; `joined:` the map joiner's records; `next_id`: the lane layer's next new id; any other key kept in `extra`. `write` puts all of them back |
| `Layer` | `Fine`, `Coarse`, `Ndt`, `Lanes`, `Stops`, `Objects`, `Scene`, `Lanemap`: folder, extension, a chunk's path; `Layer::named` |
| `scene::cut(grid, &[Soup])`, `scene::read` | the world's triangles into chunks: long ones (over 32 m) split first, each to the chunk holding its middle; one chunk back |
| `scene::soups_from_world(sdf)` (feature `sdf`: `camera-core`) | a Ravensim world's visual meshes as soups, the water left whole |
| `lanes::cut`, `lanes::join`, `lanes::read` | a Lanelet2 map into chunks; chunks' files back into one map, each id once (two different texts for one id are refused) |
| `Stop`, `Object` (`ObjectClass`, `ObjectSource`) | a stop line; a static object |
| `items::stops_from_lanes_yaml`, `objects_from_world_yaml` | the campus's `lanes.yaml` stops and `objects.yaml` |
| `write::write_layers(dir, &Sources)` | the lanes, stops, objects, scene and lane layers into a folder with a `chunks.yaml`, then the manifest as version 3; the lane layer (`Sources::lanemap`) sets `layers.lanemap` and raises `next_id`, never lowers it |
| `geom::line_chunks`, `ring_chunks`, `segment_touches` | which chunks a line or an outline touches |
| `join::join(&Join)`, `join::AreaMap::read`, `join::Footprint` (`read_area`, `reach`, `chunks_within`), `join::next_folder`, `join::Joined` | the map joiner: one area's map (`map-area`'s `ndt.pcd`, `map2d.yaml`, `labels.yaml`) into a new copy of the tiles, inside the area's footprint (its outline widened 12 m); unchanged files hard-linked; the record in `joined:` |
| `join::line_up` (`join::lineup`) | before the cut: the area map lined up on the joined areas in a 30 m ring (a slide search, then `ndt-core`'s matcher); over 2 m, 3° or a 0.3 m fit refused; nothing joined: GPS alone, the match onto the guess recorded only |
| `tile-join <area map> --footprint F --tiles DIR [--out DIR]` (a binary) | the same from the command line: writes `chunks-<n+1>/` beside the tiles, then prints the `map_cells.py --chunks` line for `cells/` |
| `tile-layers <tiles> [--osm F] [--datum LAT,LON] [--stops F] [--objects F] [--scene WORLD.sdf] [--lanemap F]` (a binary, feature `sdf`) | the same from the command line (`--lanemap`: `lanemap-import`'s one file, tiled); `pixi run campus` runs it (the campus: 2.5 s, 0.8 s without the scene) |

## Invariants

- A lanelet is written **whole** into every chunk it touches, with its own ids: joining
  keeps each id once, so whole lanelets and the routing graph come back.
- Each element's text is copied as written: a joined map holds exactly what the whole map did.
- An object is in every chunk its outline touches (one id); a stop only in its middle's.
- A layer written replaces its folder whole. Layers not given are left as they were.
- A rewrite of `chunks.yaml` keeps the layers and keys this crate doesn't know.
- A join never writes over a folder, nor through a hard link: the folder it came from never changes.

## Testing

`cargo test --features sdf` here (`tools/test.sh` runs it, with `cargo fmt` and `cargo clippy`).
