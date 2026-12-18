# world-view

## Overview

The developer window's world, as a library (the digital twin, step 4,
[the design](../../../../../docs/designs/2026-12-03_digital-twin.md#6-the-world-sim)).
Two programs draw with it:

| Program | Uses |
|---|---|
| the developer window (`dev_window`, `pixi run dev-window`) | everything: the scene, the panels, pretend data |
| the world sim (`aav_world`, `pixi run world`) | the scene and the panels, fed by the car it is attached to |
| the views in a browser (`aav_web_views`, wasm32; the digital twin, step 8) | only the `web` feature: `view` and `lanes`' text reader |

| Feature | Holds | Needs |
|---|---|---|
| `desktop` (the default) | every module but `view` | Bevy, egui, files, `rayon` |
| both | `map_look` (2D or 2.5D, north or car up, the tilted camera, the buildings' blocks, Ben's painter's order and circle; no egui) and `map_marks` (the north arrow, the scale bar, the buttons, the painter's blocks: plain egui 0.36, the one bevy_egui uses) | egui only |
| `web` | `view`: the `ViewFeed` trait, `ViewModel` (what the browser's views draw), `Recorded` (a recorded feed), the chunk grid and `.pgm` reader; `lanes::drawn`, `lanes::drawn_lanemap` (the lane layer's tiles); `stream` (the chunk streamer); `map-chunks` without `rayon` | no Bevy, no rclrs, no file reads, no `rayon`: it builds for wasm32 |

```text
a Feed (pretend data, or a program's ROS) ──▶ Update ──▶ UiState ──▶ ScenePlugin: the 3D scene
                                                               └──▶ panels::draw: the panels
```

## Interface

| Module | Holds | Bevy? |
|---|---|---|
| `scene3d` | `ScenePlugin { cubes }`: the pool of cubes, NDT's cells, the grid, the car, the plan, the road ahead, the things, the localizers, the trajectory line, the camera; `SceneSet`; `Source` (the feed); `CubesCamera` | yes |
| `panels` | the layout and every panel (egui); `UiState`, `WorldNews`. `UiState::no_car`: no car of its own in the scene (the world sim, not attached) | yes |
| `feed` | `Feed`, `Update`, the gates on commands | no, tested |
| `chunks` | the chunks loaded, their outlines, saved maps and buildings (`objects/`) | no, tested |
| `map_look` | how a map view looks (Ben, 5 Dec): `MapLook` (`#map=2.5d`, `--map 2.5d`), `Tilt` (an orthographic camera tilted 50 degrees: the map onto the screen and back), `Building` (from RavenTiles' `objects/`), `back_to_front` and `faces` (the painter's order), `hides_car` (the circle), `block_mesh` and `triangulate` (ear clipping), `scale_bar`. North is the map's +y: the map frame is ENU at the campus's datum | no, tested |
| `campus_map` (feature `web`) | the browser's MAP as the car's campus map (TODO 330): `CampusMap` (what to fetch, a street map's tile at a time; plain without one, and why), the triangles from map-core, the route (the map window's: blue, a navy edge, white arrows), the car's arrow; the colours are hud-core's `campus` (`Illustrated::FRESH`) or `campus_dark` | no, tested |
| `map_marks` | the same marks in every map view, in egui (`MarkColours`: light or dark): `compass`, `scale`, `look_buttons`, `paint_blocks` | egui only |
| `pretend` | pretend data, as a `Feed` | no, tested |
| `cells` (both features) | the map's static cells (RavenTiles' `cells/`, `tools/map_cells.py`): `read` a chunk's file, `StaticCells` (`explains`: a cube in a cell or beside one), `height_colour` (blue, lighter higher), `faces` (the faces no neighbour hides), `dynamic` (the lidar cubes the map doesn't explain), `wire_cubes`; `lod_shell` (the voxel map's cubes see-through with outlines, by `voxel_colour`: blue, lighter the higher above the road; the road's own fainter, or left out) | no, tested |
| `static3d` (`desktop`) | the cells and the stop signs in the developer window's and the world sim's 3D (`--chunks`, key Y), moved from map to odom each frame | yes |
| `pages`, `plots`, `events`, `diagnostics`, `car_frames`, `radar`, `scene`, `map_nav`, `lanes` | each tab's and layer's logic | no, tested |
| `feed` (feature `feed`, in `desktop`; serde with `wire`) | the news (`Update`) and what it carries: `car_frames`, `diagnostics`, `events`, `plots`, `radar`; no Bevy. `wire` (the screens in the browser, step 4): serde on `Update`, every variant but Cubes, Road, Picture, Map, Costmap and LocalCostmap (`aav_web`'s `update` frame); builds for wasm32 | no, tested |
| `view` (feature `web`) | the views in a browser: `ViewFeed` (frames from `/ws/car/<id>`, `/ws/views` until step 4; files from `/views/assets/` or `/maps/`; `cancel`), `ViewModel::pump` (the news in, the files wanted asked for: the campus's a few at a time, in the load order; or, when `/api/maps` answers, `Source::Maps`: the chunks through `stream`, the scene chunks read into `scene_chunks`, a new `rev` starts again), `car_now` (the pose carried on at most 0.3 s); `cars` (`/api/cars` every 5 s, when `list_cars`); the static cells round where the views look (`cells`, 150 m; let go past 260 m); the street lamps (`lamps`, 400 m; let go past 520 m; streamed, the world's rings); `stop_signs` and `lane_centres` (from `campus.sdf` and `lanes.yaml`); the buildings near the car; `progress` and `files_done_with` | no, tested |
| `stream` (feature `web`) | the chunk streamer (the screens in the browser, step 3): `Focus` (the camera, the car, its route, NDT's key), `rings` (the car's chunks and 100 m of route: fine, NDT with its key; to 200 m round the camera, 400 m above 100 m up: coarse, lanes, objects, scene, cells, lamps), `Streamer::step` (nearest first, 6 at once on HTTP/1.1 or 16 on HTTP/2, a chunk that left every ring cancelled, at most 64 MB held, the farthest let go first), `arrived`, `reset` (a new `rev`) | no, tested |
| `panel` (feature `web`) | which window a views instance draws (the screens in the browser, step 5: `?panel=world`, `debug`, `map`, `all`): the streamed layers and the whole files each wants (the world: `scene`, `lamps`, `campus.sdf`, the paint, and `cells` for its things (never drawn); the debug view: `cells`, `lanes`, the paint; the map: `coarse`, `objects`, `lanes`, asked for only where there is no street map), and the layer its loading screen waits for. `ViewModel::panel` asks only those; `attaches_by_itself` (the debug view, to a virtual car) and `attach_panel_open` | no, tested |
| `loading` (feature `web`) | the campus's load order (`Group`: the roads, the water, the buildings, the lawns, the fences, the trees), `sizes.json`'s reader, `Progress` (the loading screen's numbers, as JSON) | no, tested |

## Invariants

- No ROS here: each program brings its own (`dev_window`'s `src/ros.rs`, `aav_world`'s
  `world-app`). The library never publishes anything.
- The developer window looks and behaves as before the move (3 Dec: same 92 tests, same
  picture).

## Verification

```sh
cd ros/view/aav_dev_window && cargo test --release -p world-view   # the desktop's (Bevy)
cd ros/view/aav_dev_window && cargo test -p world-view --no-default-features --features web   # tools/test.sh runs it
```
