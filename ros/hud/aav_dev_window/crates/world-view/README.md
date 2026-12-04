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
| `web` | `view`: the `ViewFeed` trait, `ViewModel` (what the browser's views draw), `Recorded` (a recorded feed), the chunk grid and `.pgm` reader; `lanes::drawn` | no Bevy, no rclrs, no file reads, no `rayon`: it builds for wasm32 |

```text
a Feed (pretend data, or a program's ROS) ──▶ Update ──▶ UiState ──▶ ScenePlugin: the 3D scene
                                                               └──▶ panels::draw: the panels
```

## Interface

| Module | Holds | Bevy? |
|---|---|---|
| `scene3d` | `ScenePlugin { cubes }`: the pool of cubes, NDT's cells, the grid, the car, the plan, the road ahead, the things, the localizers, the squiggly line, the camera; `SceneSet`; `Source` (the feed); `CubesCamera` | yes |
| `panels` | the layout and every panel (egui); `UiState`, `WorldNews`. `UiState::no_car`: no car of its own in the scene (the world sim, not attached) | yes |
| `feed` | `Feed`, `Update`, the gates on commands | no, tested |
| `chunks` | the chunks loaded, their outlines and saved maps | no, tested |
| `pretend` | pretend data, as a `Feed` | no, tested |
| `pages`, `plots`, `events`, `diagnostics`, `car_frames`, `radar`, `scene`, `map_nav`, `lanes` | each tab's and layer's logic | no, tested |
| `view` (feature `web`) | the views in a browser: `ViewFeed` (frames from `/ws/views`, files from `/views/assets/`), `ViewModel::pump` (the news in, the files wanted asked for), `car_now` (the pose carried on at most 0.3 s) | no, tested |

## Invariants

- No ROS here: each program brings its own (`dev_window`'s `src/ros.rs`, `aav_world`'s
  `world-app`). The library never publishes anything.
- The developer window looks and behaves as before the move (3 Dec: same 92 tests, same
  picture).

## Verification

```sh
cd ros/hud/aav_dev_window && cargo test --release -p world-view   # the desktop's (Bevy)
cd ros/hud/aav_dev_window && cargo test -p world-view --no-default-features --features web   # tools/test.sh runs it
```
